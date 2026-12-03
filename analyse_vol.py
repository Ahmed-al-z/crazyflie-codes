"""
Analyse un vol enregistre par petit_saut.py.
  python3 analyse_vol.py                 -> dernier vol dans logs/
  python3 analyse_vol.py logs/vol_X.csv  -> un vol precis
Affiche un diagnostic + sauvegarde un graphique .png a cote du .csv
"""

import csv
import glob
import math
import os
import sys

ICI = os.path.dirname(os.path.abspath(__file__))

if len(sys.argv) > 1:
    chemin = sys.argv[1]
else:
    fichiers = glob.glob(os.path.join(ICI, "logs", "vol_*.csv"))
    if not fichiers:
        sys.exit("Aucun log dans logs/")
    chemin = max(fichiers, key=os.path.getmtime)

with open(chemin, newline="") as f:
    lignes = list(csv.DictReader(f))
data = [l for l in lignes if l["t"]]
evts = [(l["t"], l["evenement"]) for l in lignes if l["evenement"]]


def col(nom, rows=None):
    out = []
    for l in rows if rows is not None else data:
        try:
            out.append(float(l[nom]))
        except (ValueError, KeyError, TypeError):
            out.append(float("nan"))
    return out


def ok(v):
    return [x for x in v if not math.isnan(x)]


print(f"Fichier : {chemin}\n")
print("=== Evenements ===")
for t, e in evts:
    print(f"  {t:>7} s  {e}" if t else f"           {e}")

print("\n=== Diagnostic ===")
alertes = 0

def alerte(msg):
    global alertes
    alertes += 1
    print("  [!] " + msg)

vol = [l for l in data if l["phase"] in ("montee", "hover", "descente")]
hover = [l for l in data if l["phase"] == "hover"]

# Retard radio : temps entre l'envoi de la 1re poussee et le moment ou le drone l'applique
tc, tr, tt = col("thrust"), col("thrust_recu"), col("t")
i_env = next((i for i, v in enumerate(tc) if v > 0), None)
i_rec = next((i for i, v in enumerate(tr) if not math.isnan(v) and v > 1000), None)
if i_env is not None and i_rec is not None:
    lat = tt[i_rec] - tt[i_env]
    print(f"  Retard radio (ordre -> drone) : ~{lat * 1000:.0f} ms")
    if lat > 0.15:
        alerte("Retard radio trop grand -> les corrections arrivent trop tard, le drone "
               "fait n'importe quoi (radio saturee, VM lente, interferences WiFi)")

# Derive horizontale
xs, ys = col("x", vol), col("y", vol)
pts = [(x, y) for x, y in zip(xs, ys) if not (math.isnan(x) or math.isnan(y))]
if pts:
    x0, y0 = pts[0]
    dmax = max(math.hypot(x - x0, y - y0) for x, y in pts)
    print(f"  Derive horizontale max : {dmax * 100:.0f} cm")
    if dmax > 0.3:
        alerte("Le drone s'eloigne beaucoup de son point de depart")

# Batterie
vb = ok(col("vbat"))
if vb:
    print(f"  Batterie : debut {vb[0]:.2f} V, mini {min(vb):.2f} V")
    if min(vb) < 3.3:
        alerte("Batterie descend sous 3.3 V en vol -> batterie faible ou usee, moteurs sans marge")

# Angles
rp = ok([abs(x) for x in col("roll") + col("pitch")])
if rp:
    print(f"  Angle max (roll/pitch) : {max(rp):.1f} deg")
    if max(rp) > 15:
        alerte("Le drone penche fort -> voir les moteurs ci-dessous et le graphique roll/pitch")

# Moteurs
rows_m = hover or vol
if rows_m:
    moy = []
    for i in range(1, 5):
        v = ok(col(f"m{i}", rows_m))
        moy.append(sum(v) / len(v) if v else float("nan"))
    if not any(math.isnan(m) for m in moy):
        m_moy = sum(moy) / 4
        print("  Moteurs (moyenne en vol) : " +
              "  ".join(f"M{i + 1}={m:.0f}" for i, m in enumerate(moy)))
        for i, m in enumerate(moy):
            ecart = (m - m_moy) / m_moy * 100
            if ecart > 12:
                alerte(f"M{i + 1} travaille {ecart:.0f}% de plus que la moyenne -> "
                       f"moteur/helice M{i + 1} faible, helice abimee, "
                       f"ou poids decale vers M{i + 1}")
        tous = ok(col("m1", vol) + col("m2", vol) + col("m3", vol) + col("m4", vol))
        if tous and max(tous) >= 65000:
            alerte("Au moins un moteur a fond (65535) -> plus aucune marge de correction "
                   "(trop lourd ou batterie faible)")

# Decollage
for t, e in evts:
    if e.startswith("Decollage detecte"):
        th = int(e.split("=")[1])
        print(f"  Poussee de decollage : {th} ({th / 65535 * 100:.0f}% du max)")
        if th > 52000:
            alerte("Poussee de decollage tres haute -> drone trop lourd ou batterie faible")

# Altitude en hover
if hover:
    zs = ok(col("z", hover))
    if zs:
        m = sum(zs) / len(zs)
        std = math.sqrt(sum((z - m) ** 2 for z in zs) / len(zs))
        print(f"  Hover : hauteur moyenne {m * 100:.1f} cm, variation +/- {std * 100:.1f} cm")
        if std > 0.02:
            alerte("Altitude qui oscille -> baisser KP et KI, ou augmenter un peu KD")

# Intégrateurs du PID embarque (accumulation de correction)
for nom in ("rate_roll_I", "rate_pitch_I", "att_roll_I", "att_pitch_I"):
    v = ok([abs(x) for x in col(nom)])
    if v and max(v) > 0:
        print(f"  Integrateur embarque {nom} : max {max(v):.0f}")

# Angle au sol
r0, p0 = ok(col("roll"))[:1], ok(col("pitch"))[:1]
if r0 and p0 and (abs(r0[0]) > 2 or abs(p0[0]) > 2):
    alerte(f"Au sol le drone mesure roll={r0[0]:.1f} pitch={p0[0]:.1f} deg -> "
           "sol pas plat, drone pose de travers, ou capteur decale")

# Decollage rate
if not vol:
    alerte("Le drone n'a pas quitte le sol")

# Flow
sq = ok(col("squal", vol))
if sq:
    print(f"  Qualite sol (squal) en vol : moyenne {sum(sq) / len(sq):.0f}")

if alertes == 0:
    print("  Rien d'anormal detecte.")

# ===== Graphiques =====
try:
    import matplotlib
    if not os.environ.get("DISPLAY"):
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    sys.exit("\n(matplotlib pas installe : pip install matplotlib  -> pour les graphiques)")

t = col("t")
fig, ax = plt.subplots(7, 1, figsize=(10, 16), sharex=True)

ax[0].plot(t, [z * 100 for z in col("z")], label="hauteur mesuree")
ax[0].plot(t, [z * 100 for z in col("z_cible")], "--", label="consigne")
ax[0].set_ylabel("cm")
ax[0].legend()

ax[1].plot(t, col("thrust"), label="thrust envoye")
ax[1].plot(t, col("thrust_recu"), label="thrust recu par le drone")
ax[1].plot(t, col("P"), label="P", alpha=0.6)
ax[1].plot(t, col("I"), label="I", alpha=0.6)
ax[1].plot(t, col("D"), label="D", alpha=0.6)
ax[1].legend()

ax[2].plot(t, col("roll"), label="roll")
ax[2].plot(t, col("pitch"), label="pitch")
ax[2].set_ylabel("deg")
ax[2].legend()

for i in range(1, 5):
    ax[3].plot(t, col(f"m{i}"), label=f"M{i}")
ax[3].set_ylabel("moteurs")
ax[3].legend()

ax[4].plot(t, col("rate_roll_I"), label="rate roll I")
ax[4].plot(t, col("rate_pitch_I"), label="rate pitch I")
ax[4].plot(t, col("att_roll_I"), label="att roll I")
ax[4].plot(t, col("att_pitch_I"), label="att pitch I")
ax[4].set_ylabel("integrateurs\nembarques")
ax[4].legend()

ax[5].plot(t, [v * 100 for v in col("x")], label="x (avant)")
ax[5].plot(t, [v * 100 for v in col("y")], label="y (gauche)")
ax[5].plot(t, col("cmd_pitch"), "--", label="pitch demande (deg)")
ax[5].plot(t, col("cmd_roll"), "--", label="roll demande (deg)")
ax[5].set_ylabel("position cm\n/ angle deg")
ax[5].legend()

ax[6].plot(t, col("vbat"))
ax[6].set_ylabel("V batterie")
ax[6].set_xlabel("temps (s)")

for a in ax:
    a.grid(alpha=0.3)
    for te, e in evts:
        if te:
            a.axvline(float(te), color="gray", ls=":", lw=0.8)

fig.suptitle(os.path.basename(chemin))
fig.tight_layout()
png = chemin.replace(".csv", ".png")
fig.savefig(png, dpi=100)
print(f"\nGraphique : {png}")
if os.environ.get("DISPLAY"):
    plt.show()
