# -*- coding: utf-8 -*-
"""Configuration de la cellule (surchargeable par variables d'environnement)."""
import os

# Robot FANUC R-30iB Mate
ROBOT_IP = os.environ.get("ROBOT_IP", "192.168.0.20")
ROBOT_PORT = int(os.environ.get("ROBOT_PORT", "59002"))
WEB_PORT = int(os.environ.get("WEB_PORT", "8000"))
SOCKET_TIMEOUT = float(os.environ.get("SOCKET_TIMEOUT", "5"))

# Transport du dessin vers le robot (option A : pas de R648 User Socket
# Messaging, donc pas de socket KAREL). Le PC ecrit DESSIN.TXT puis :
#   "local" (defaut) : le fichier reste dans EXPORT_DIR et est servi
#           par serveur_ftp_cellule.bat (lecture seule) : le robot vient
#           le lire par le tag client FTP C1: (karel/recv_path.kl lit
#           C1:DESSIN.TXT, avec repli UD1:) ;
#   "usb" : copie vers USB_PATH, cle a brancher sur le port USB du
#           controleur (peripherique UD1:) ;
#   "ftp" : depot par FTP sur le serveur du controleur (MD:) - ne
#           fonctionne PAS sur ce controleur (login refuse : 530),
#           garde pour reference.
TRANSPORT = os.environ.get("TRANSPORT", "local")
# Dossier du fichier genere : chemin ABSOLU (racine du projet / uploads).
# Avant c etait "uploads" relatif : si l app etait lancee depuis un autre
# dossier (ex. le parent du projet), DESSIN.TXT etait ecrit dans
# <dossier de lancement>/uploads au lieu du projet, et le robot lisait
# via C1: un fichier qui ne se mettait pas a jour.
EXPORT_DIR = os.environ.get(
    "EXPORT_DIR",
    os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                 "uploads"))
DESSIN_FILE = os.environ.get("DESSIN_FILE", "DESSIN.TXT")
USB_PATH = os.environ.get("USB_PATH", "E:/")           # ou la cle USB apparait sur le PC
FTP_USER = os.environ.get("FTP_USER", "fanuc")   # compte FTP defini sur le controleur
FTP_PASS = os.environ.get("FTP_PASS", "fanuc")

# Points max par lot = nombre de PR reserves au dessin sur le robot
# (PR[74..100] : 27 PR, les autres etant utilises par la cellule).
# Une trajectoire plus longue est DECOUPEE en sous-lots dont le premier
# point repete le dernier trace : le stylo se repose exactement dessus
# (pas de trou, juste un leve de stylo au raccord).
LOT_MAX_POINTS = int(os.environ.get("LOT_MAX_POINTS", "27"))

# Dessin : etalonnage px -> mm, hauteur de trace et hauteur de deplacement
SCALE_MM_PER_PX = float(os.environ.get("SCALE_MM_PER_PX", "0.2"))
# Decalage de l origine du dessin dans l UFRAME actif du robot (UF 5) :
# coin origine de la feuille mesure le 11.12.2026 (pointe du stylo posee
# sur le coin : X=91.9, Y=201.8, Z=-15). Si la feuille bouge, mettre a jour
# ces deux valeurs (ou OFFSET_X_MM / OFFSET_Y_MM en variable d environnement).
OFFSET_X_MM = float(os.environ.get("OFFSET_X_MM", "91.9"))
OFFSET_Y_MM = float(os.environ.get("OFFSET_Y_MM", "201.8"))
Z_MM = float(os.environ.get("Z_MM", "-15.0"))                 # feutre en contact
Z_TRAVEL_MM = float(os.environ.get("Z_TRAVEL_MM", "-80.0"))   # feutre leve entre formes
W_DEG = float(os.environ.get("W_DEG", "0.0"))   # UF cellule : axe Z vers la feuille,
                                               # stylo vers le bas = W 0 (PR[10] temoin)
P_DEG = float(os.environ.get("P_DEG", "0.0"))
R_DEG = float(os.environ.get("R_DEG", "0.0"))
MIN_AREA_PX = int(os.environ.get("MIN_AREA_PX", "80"))

# Reconnaissance des primitives (code 2) et trajectoires interieures
INNER_TRAJECTORIES = os.environ.get("INNER_TRAJECTORIES", "1") == "1"  # tracer les traits interieurs de l'image
INNER_MIN_GAP_PX = float(os.environ.get("INNER_MIN_GAP_PX", "8.0"))  # ecart mini trait interieur / contour (px)
TRAIT_MAX_W_PX = float(os.environ.get("TRAIT_MAX_W_PX", "3.0"))  # epaisseur max d'un petit trait lineaire (px)
MIN_TRAIT_PX = float(os.environ.get("MIN_TRAIT_PX", "3.0"))     # longueur mini d'un petit trait lineaire (px)
CORNER_MIN_DEG = float(os.environ.get("CORNER_MIN_DEG", "35.0"))  # deviation mini d'un angle
LINE_TOL_PX = float(os.environ.get("LINE_TOL_PX", "1.5"))        # tolerance d'alignement (px)
ARC_TOL_PX = float(os.environ.get("ARC_TOL_PX", "2.0"))          # tolerance arc / cercle (px)
ARC_CHORD_MM = float(os.environ.get("ARC_CHORD_MM", "0.5"))     # fleche max arc/polygone (mm) : ecart du point au cercle vrai (0.3 = plus fin, plus de points)
ARC_MAX_STEP_DEG = float(os.environ.get("ARC_MAX_STEP_DEG", "60"))  # pas angulaire max entre 2 points d'arc (degres ; 30/45 avant ; 60 = 7 points par cercle de 2.7 mm au lieu de 9, fleche 0.37 mm invisible au feutre)
# Contours LIBRES (ni ligne ni arc) : tolerance de simplification (px).
# Avant : 2.0 px partages avec ARC_TOL_PX ; 1.5 px = 0.30 mm, contour
# plus fin. Plus petit = plus precis mais plus de points.
FREE_TOL_PX = float(os.environ.get("FREE_TOL_PX", "1.5"))
# Nettoyage final des trajectoires (CODE 2, en mm, tous types confondus) :
# un point plus proche que MIN_SEG_MM du precedent saute ; une suite de
# points alignee a LINE_TOL_MM pres devient un segment 2 points ; puis
# Douglas-Peucker a SIMPLIFY_TOL_MM. Ces tolerances restent SOUS la
# fleche des arcs (ARC_CHORD_MM) : les cercles ne sont jamais appauvris.
# SIMPLIFY_TOL_MM = 0 desactive tout le nettoyage.
MIN_SEG_MM = float(os.environ.get("MIN_SEG_MM", "0.5"))
LINE_TOL_MM = float(os.environ.get("LINE_TOL_MM", "0.25"))
SIMPLIFY_TOL_MM = float(os.environ.get("SIMPLIFY_TOL_MM", "0.2"))

# Noir et blanc (code 1)
BW_MEDIAN_PX = int(os.environ.get("BW_MEDIAN_PX", "3"))  # nettoyage des pixels isoles apres seuillage (0 = desactive)

# Mode squelette (dessins au trait : traits fins entrelaces, ex. cercles a rayons)
SQUELETTE_MAX_PX = float(os.environ.get("SQUELETTE_MAX_PX", "6.0"))            # demi-epaisseur max d'un composant "dessin au trait" (0 = desactive)
# Regle etendue du mode squelette (11.12) : une composante dont cette PART
# d encre au moins est fine (demi-epaisseur <= SQUELETTE_MAX_PX) passe aussi
# en squelette. Utile quand un reseau de traits fins est RELIE a une forme
# epaisse (ex. icone Ludo : grilles + cercles + carre central tout connecte) :
# l epaisseur MAX reste elevee mais l encre est majoritairement fine.
# Le squelette trace l AXE des traits (une ligne par trait de grille au lieu
# d une trajectoire fermee par cellule). 0 = comportement historique.
SQUELETTE_MIN_PART_PCT = float(os.environ.get("SQUELETTE_MIN_PART_PCT", "60"))
# Ordonnance des trajectoires : chaque trajectoire commence par un
# deplacement stylo leve depuis la fin de la precedente. 1 = dessiner
# toujours la forme la plus PROCHE (retournement des formes ouvertes,
# cercles demarres au point le plus proche) : -82 % de trajet en l air
# sur l icone testee (2420 -> 434 mm), puis 2-opt + re-axage des
# contours fermes (17.12) : 295 mm (-29 % de plus). 0 = ordre d extraction.
TRAJ_NEAREST = os.environ.get("TRAJ_NEAREST", "1") == "1"
SQUELETTE_ELAGUE_PX = float(os.environ.get("SQUELETTE_ELAGUE_PX", "4.0"))      # epines supprimees du squelette (px)
SQUELETTE_JONCTION_PX = float(os.environ.get("SQUELETTE_JONCTION_PX", "8.0"))  # rayon de regroupement des croisements (px)
SQUELETTE_VIRAGE_DEG = float(os.environ.get("SQUELETTE_VIRAGE_DEG", "35.0"))
   # virage max pour fusionner deux traits alignes (deg)
SQUELETTE_LIGNE_RMS_PX = float(os.environ.get("SQUELETTE_LIGNE_RMS_PX", "1.2"))  # RMS max pour reconnaitre une ligne du squelette (px)

# Camera Sony XC-56 (analogique -> frame grabber = peripherique video)
CAM_INDEX = int(os.environ.get("CAM_INDEX", "0"))

# Autorisation S7-1500 (snap7 : PUT/GET actifs sur le PLC)
PLC_IP = os.environ.get("PLC_IP", "192.168.0.10")
PLC_RACK = int(os.environ.get("PLC_RACK", "0"))
PLC_SLOT = int(os.environ.get("PLC_SLOT", "1"))
PLC_DB = int(os.environ.get("PLC_DB", "100"))
PLC_BYTE = int(os.environ.get("PLC_BYTE", "0"))
PLC_BIT = int(os.environ.get("PLC_BIT", "0"))

# Seuil de correction : si taux d'erreur >= 10 %, regenerer les trajectoires
ERROR_THRESHOLD_PCT = float(os.environ.get("ERROR_THRESHOLD_PCT", "10.0"))

# DEMO=1 (defaut) : sans robot ni PLC, les envois sont autorises/simules.
# Mettre DEMO=0 en production.
DEMO = os.environ.get("DEMO", "1") == "0"
