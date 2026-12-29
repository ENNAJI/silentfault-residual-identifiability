# X1-c — simulateur autonome (agent jumeau numérique A7)

*25/12/2026, mis à jour le 28/12/2026 (structure par vecteur). Scripts de l'article X1-c (campagnes, analyse, anomalies, centrage, conception, figures) pour le **Skywalker X8**. Les modules du simulateur (`flight`, `twin`, `x8`, `aircraft`, `aerosonde`, `control`, `timing`, `experiments`, `figstyle`, `model3d`) sont dans le dossier parent `../` (`01-Modeles/X8/Simulateur/`), importé par `chemins.py` (`import chemins` en tête de chaque script). Le Carbon Z T-28 a son propre simulateur complet : `01-Modeles/T-28/Simulateur/`.*

| Script X1-c | Rôle |
|---|---|
| `chemins.py` | Ajoute le noyau `../` au chemin d'import ; sorties dans `results/` et `figures/` |
| `twin_campaigns.py` | Campagnes T1 (fausses alarmes), T2 (détection et réaction), T4 (recalage), T5 (simulation anticipée) ; sorties dans `results/` |
| `analyse_x1c.py`, `anomalies.py`, `centrage.py`, `conception.py`, `figures_*.py` | Statistiques, scénarios par composant, centrage, conception physique, figures |

Modules du noyau utilisés (dans `../`) :

| Fichier | Rôle |
|---|---|
| `twin.py` | Agent jumeau A7 : modèle nominal du X8, résidus normalisés, test fenêtré (0,2 s, seuils 8 sur les trois voies, confirmation 50 ms ; incidence et dérapage reconstruits par les accéléromètres), classification moteur / actionneur / blocage, position de blocage, recalage de l'efficacité (moindres carrés récursifs), simulation anticipée des modes de repli |
| `flight.py` | Simulation en boucle fermée ; option `twin=dict(react, update, rollout)` ; pannes `MOTOR` (poussée nulle, A4 vivant) et `EFFLOSS` (autorité de l'élevon gauche × `block`) ; `abort_manoeuvre` (défaut : interruption de la manœuvre en mode de repli seulement si le jumeau est actif) |
| `x8.py`, `aircraft.py`, `aerosonde.py` | Modèle 6 ddl du Skywalker X8 (Gryte et al., 2018) ; `MOTOR_OFF`, `EFF_L` |
| `control.py` | Lois PID, INDI (efficacité recalée `ext_theta`), INDI-SM, INDI+PID ; TECS ; guidage L1 |
| `timing.py` | Modèles temporels (STM32H523) |
| `experiments.py` | Fonctions communes des campagnes (vol avec rejeu contrefactuel) |
| `figstyle.py`, `model3d.py` | Style des figures ; modèle 3D et silhouettes d'avion |

**Lancer les campagnes :** `python3 twin_campaigns.py T1,T2,T4,T5` (≈ 20–40 min sur 12 cœurs).
