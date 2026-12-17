# fanuc-vision-pc

**Cellule de création de dessin** : le PC reçoit une image, en extrait les
formes, et le robot FANUC (stylo dans la pince) **les dessine**. Les trajectoires
partent vers le contrôleur R-30iB Mate (LR Mate 200iD/4S) par fichier
`DESSIN.TXT` que le robot lit **directement sur le PC** via le tag client
FTP `C1:` (serveur `serveur_ftp_cellule.bat`), avec repli automatique sur
la clé USB (`UD1:`) ; une caméra vérifie le dessin obtenu.

## Architecture

| Équipement | Rôle |
|---|---|
| PC vision | dépôt de l'image, traitement, extraction des formes, génération de `DESSIN.TXT` servi par le serveur FTP intégré (`serveur_ftp_cellule.bat`), page web |
| R-30iB Mate | lit `DESSIN.TXT` par lot (KAREL `recv_path.kl`, sans option Socket Messaging) **sur le PC** via le tag client FTP `C1:` (repli clé USB `UD1:`), charge chaque trajectoire dans PR[74..100] (27 PR réservés au dessin) |
| S7-1500 | lance le cycle (UOP/PNS sur PROFINET) et **autorise ou refuse l'envoi** des corrections (bit DB100.DBX0.0) |
| Sony XC-56 | photo du dessin réalisé pour l'étape de vérification (analogique → frame grabber du PC) |

## Réseau de la cellule

Deux liaisons cohabitent sur le switch de la cellule (plan TIA) :

| Équipement | Adresse | Rôle |
|---|---|---|
| RFID RF180C | `192.168.0.1` | identification des pièces |
| S7-1500 (CPU 1511-1 PN) | `192.168.0.10` | automate, autorise l'envoi |
| Robot, port PROFINET | `192.168.0.20` | lien automate (TIA `r30ib-device`) |
| PC vision | `192.168.0.50` | place officielle du PC dans la cellule |
| HMI KTP700 | `192.168.0.100` | pupitre |
| Caméra DCR248i | `192.168.0.120` | iRVision |
| **Robot, Port#1** (carte principale) | **`192.168.1.20/24`** | **liaison FTP dessin** — à câbler au switch |
| **PC vision** (2ᵉ IP, même carte) | **`192.168.1.10/24`** | cible du tag `C1:` |

Mise en service du lien FTP dessin (une seule fois) :

1. câbler le **Port#1 du contrôleur** (carte principale) sur le switch
   de la cellule — pas celui de la c
arte PROFINET, déjà utilisé ;
2. sur le PC, ajouter l'IP du lien sur la carte Ethernet reliée au
   switch (PowerShell administrateur) :
   `New-NetIPAddress -IPAddress 192.168.1.10 -PrefixLength 24 -InterfaceAlias "Ethernet 2"` ;
3. au pendant (MENU → SETUP → Host Comm → F1 [TYPE] → TCP/IP) :
   Port#1 = `192.168.1.20`, masque `255.255.255.0`, et l'entrée
   d'hôtes `[PC] 192.168.1.10` ;
4. créer le tag client `C1:` (Clients → C1 [DETAIL] : protocole
   **FCTP**, Server IP/Hostname `192.168.1.10`, Username `fanuc`,
   Password `fanuc`) ;
5. tester : écran TCP/IP → ping sur la ligne `[PC] 192.168.1.10`
   (« Ping 192.168.1.10 succeeded »), puis FILE → `C1:` → [DIR] :
   `DESSIN.TXT` doit se lister.

## Pipeline en 4 étapes

1. `pipeline/step1_bw.py` — noir & blanc : carte **« distance au blanc »** (255 − canal le plus clair : les couleurs claires — jaune, rouge — restent de l'encre, un passage en niveaux de gris les perdrait), flou gaussien, seuil d'Otsu, nettoyage médian (`BW_MEDIAN_PX`)
2. `pipeline/step2_contours.py` — formes : `cv2.findContours` (formes claires ou sombres, détection automatique), reconnaissance des primitives — **angulaire** (lignes reliées par des angles), **ligne**, **arc**, **cercle** —, conversion px → mm, trajectoires fermées, et **traits intérieurs de l'image** (`INNER_TRAJECTORIES`) : les contours internes réellement dessinés à l'intérieur des formes sont extraits via la hiérarchie et tracés avec le moins de points possible — **jamais de remplissage généré** ; les **petits traits linéaires** (fins, d'aire quasi nulle) sont reconnus même sous `MIN_AREA_PX` et réduits à leur axe en **2 points** (`TRAIT_MAX_W_PX`, `MIN_TRAIT_PX`) ; arcs et cercles sont interpolés en points (`ARC_CHORD_MM`) car le TP ne trace que des lignes ; **dessins au trait** (`SQUELETTE_MAX_PX`) : les composantes fines (cercles entrelacés avec leurs rayons, lettres…) sont amincies en **squelette** (Guo-Hall), leurs traits suivis sur leur **axe médian** puis fusionnés — d
eux rayons opposés d'une même droite donnent **une seule ligne à 2 points**, les arcs d'un même cercle se recollent en **un cercle complet**
3. `pipeline/step3_ascii.py` — **`DESSIN.TXT`** pour le R-30iB Mate (transport par fichier, l'option User Socket Messaging R648 n'étant pas installée) : une trajectoire par **lot autonome** — un point d'approche à `Z_TRAVEL_MM` (**feutre levé**), les points de trace, un point de remontée à `Z_TRAVEL_MM` — chaque lot tenant dans les 27 PR du dessin (`LOT_MAX_POINTS`), une trajectoire plus longue étant **découpée en sous-lots** au point de raccord répété (le stylo se repose exactement sur le trace, sans trou) — puis dépôt selon `TRANSPORT` : `local` (le fichier reste dans `EXPORT_DIR`, servi par `serveur_ftp_cellule.bat` : le robot le lit via `C1:`), `usb` (copie sur la clé USB à brancher sur le port du contrôleur, périphérique `UD1:`) ou `ftp` (dépôt sur le serveur FTP du contrôleur — non fonctionnel sur ce contrôleur, cf. « Réseau de la cellule »)
4. `pipeline/step4_verify.py` — photo de la caméra XC-56, comparaison avec l'image de référence ; si le taux d'erreur ≥ 10 %, le dessin est recalculé **et renvoyé au robot seulement si la S7-1500 l'autorise** (`pipeline/plc.py`, snap7)

## Installation

```bash
pip install -r requirements.txt
```

requirements.txt : `opencv-python`, `numpy`, `python-snap7`.

### PC vision prêt en une commande

```bash
bash setup.sh
```

Le script crée un environnement virtuel `.venv`, installe les dépendances et
vérifie qu'OpenCV fonctionne. Ensuite :

```bash
source .venv/bin/activate && python app.py
```

## Démarrage

1. **`serveur_ftp_cellule.bat`** — clic droit → **Exécuter en tant
   qu'administrateur** : installe pyftpdlib, crée les règles pare-feu
   (port 21, passifs 50000-50100, ping) et sert `uploads/` en lecture
   seule (compte `fanuc`/`fanuc`) — **laisser la fenêtre ouverte** ;
2. serveur web :

```bash
ROBOT_IP=192.168.0.20 PLC_IP=192.168.0.10 python app.py
```

3. ouvrir `http://localh
ost:8000/` dans un navigateur.

## Visual Studio Code

Ouvrir le dossier du projet dans VS Code (extension **Python** installée) :

- **Run and Debug (F5) ▸ "Serveur web (app.py) - hôte"** : lance le serveur web
  (hôte) avec les variables d'environnement pré-remplies ;
- **Run and Debug ▸ "Code 2 : calcul des formes (debug pas à pas)"** : applique
  les codes 1 et 2 sur `uploads/design.png` (ou l'image passée en argument),
  affiche les formes, sauvegarde `uploads/bw.png` et `uploads/preview.png`
  et imprime la trame ASCII du code 3 ;
- placer des **points d'arrêt** dans `pipeline/step2_contours.py`
  (`extract`) ou `pipeline/step3_ascii.py` (`dessin_txt`) pour dérouler les
  calculs pas à pas ;
- l'extension **Remote - SSH** permet de faire tout cela à distance sur le
  PC vision de la cellule (le calcul reste sur le PC, jamais dans le navigateur) ;
- **Dev Containers** : le dossier `.devcontainer/` permet d'ouvrir le projet
  dans un conteneur prêt à l'emploi via la commande « Dev Containers:
  Reopen in Container » (dépendances et port 8000 déjà configurés).

La page web permet de :

- déposer une image (PNG/JPG) ;
- la traiter en noir et blanc ;
- extraire les formes, avec la **liste complète des points** de chaque
  trajectoire, leur **type** (angulaire, ligne, arc, cercle, mixte)
  et les PR correspondants ;
- envoyer le dessin au robot (bouton désactivé si le PLC refuse) ;
- lancer la vérification caméra avec le verdict d'erreur.

## Configuration (variables d'environnement)

| Variable | Défaut | Description |
|---|---|---|
| `ROBOT_IP` | 192.168.0.20 | adresse IP du R-30iB Mate |
| `ROBOT_PORT` | 59002 | port du tag SM serveur (inutilisé en transport par fichier) |
| `TRANSPORT` | local | transport du dessin : `local` (`DESSIN.TXT` reste dans `EXPORT_DIR`, servi par `serveur_ftp_cellule.bat` — le robot le lit via `C1:`), `usb` (copie sur la clé, `USB_PATH` ; le `.kl` lit alors `UD1:` en repli) ou `ftp` (dépôt vers le contrôleur, `MD:` — **ne fonctionne pa
s sur ce contrôleur**, cf. « Réseau de la cellule ») |
| `EXPORT_DIR` | uploads | dossier local où `DESSIN.TXT` est généré |
| `DESSIN_FILE` | DESSIN.TXT | nom du fichier du dessin |
| `USB_PATH` | E:/ | lettre/dossier où la clé USB apparaît sur le PC |
| `FTP_USER`, `FTP_PASS` | fanuc, fanuc | identifiants du compte FTP (mode `ftp` uniquement) |
| `LOT_MAX_POINTS` | 27 | points max par lot = les 27 PR du dessin (PR[74..100]) ; une trajectoire plus longue est découpée en sous-lots |
| `WEB_PORT` | 8000 | port du serveur web |
| `SCALE_MM_PER_PX` | 0.2 | étalonnage px → mm (à affiner !) |
| `OFFSET_X_MM`, `OFFSET_Y_MM` | 91.9, 201.8 | position du coin origine de la feuille dans l'UFRAME actif (mesurée le 11.12.2026) : le dessin part de la feuille et non de (0,0) du repère |
| `Z_MM` | -15.0 | hauteur de **trace** (feutre en contact avec le support) |
| `Z_TRAVEL_MM` | -80.0 | hauteur de **déplacement** entre les formes (feutre levé) |
| `W_DEG`, `P_DEG`, `R_DEG` | 0, 0, 0 | orientation imposée à l'outil (UF de la cellule : axe Z vers la feuille, stylo vers le bas = W 0, vérifié sur PR[10]) |
| `MIN_AREA_PX` | 80 | aire minimale d'une forme |
| `INNER_TRAJECTORIES` | 1 | tracer aussi les traits intérieurs dessinés dans l'image (0 = contours externes seuls) |
| `INNER_MIN_GAP_PX` | 8.0 | écart minimal entre un trait intérieur et le contour (moins = intérieur du trait, ignoré) |
| `TRAIT_MAX_W_PX` | 3.0 | épaisseur maximale d'un petit trait linéaire (px) |
| `MIN_TRAIT_PX` | 8.0 | longueur minimale d'un petit trait linéaire (px) |
| `CORNER_MIN_DEG` | 35.0 | déviation minimale pour qu'un sommet soit un angle |
| `LINE_TOL_PX` | 1.5 | tolérance d'alignement d'une ligne (px) |
| `ARC_TOL_PX` | 2.0 | tolérance d'ajustement d'un arc ou cercle (px) |
| `ARC_CHORD_MM` | 0.5 | flèche max entre un point d'arc et le cercle vrai (mm ; 0.3 = plus fin, plus de points) |
| `ARC_MAX_STEP_DEG` | 60 | pas angulaire max entre deux points d'arc (degrés ; 30/45 avant ; borné aussi par la flèche `ARC_CHORD_MM`) |
| `FREE_TOL_PX` | 1.5 | tolérance des contours libres, ni ligne ni arc (px ; avant 2.0 partagé avec `ARC_TOL_PX`) |
| `MIN_SEG_MM` | 0.5 | nettoyage final : un point plus proche que ça du précédent saute (mm) |
| `LINE_TOL_MM` | 0.25 | nettoyage final : suite de points alignés à ça près → segment 2 points (mm) |
| `SIMPLIFY_TOL_MM` | 0.2 | nettoyage final Douglas-Peucker (mm ; 0 = désactivé ; tolérances < `ARC_CHORD_MM` pour ne jamais appauvrir les cercles) |
| `BW_MEDIAN_PX` | 3 | nettoyage des pixels isolés après le seuillage (0 = désactivé) |
| `SQUELETTE_MAX_PX` | 6.0 | demi-épaisseur max d'une composante « dessin au trait » (0 = désactivé) |
| `SQUELETTE_MIN_PART_PCT` | 60 | part minimale d'encre fine (≤ `SQUELETTE_MAX_PX`) pour passer en squelette quand la composante contient aussi du trait épais (0 = règle historique tout-ou-rien) |
| `TRAJ_NEAREST` | 1 | ordonnance des trajectoires : « plus proche d'abord » (retournement des formes ouvertes, cercles démarrés au point le plus proche, -82 % de trajet stylo levé), puis 2-opt (inversions de blocs) + ré-axage des cercles (-29 % supplémentaires : 414 → 295 mm sur l'icône testée ; 0 = ordre d'extraction) |
| `SQUELETTE_ELAGUE_PX` | 4.0 | épines supprimées du squelette (px) |
| `SQUELETTE_JONCTION_PX` | 8.0 | rayon de regroupement des croisements (px) |
| `SQUELETTE_VIRAGE_DEG` | 35.0 | virage max pour fusionner deux traits alignés (deg) |
| `SQU
ELETTE_LIGNE_RMS_PX` | 1.2 | RMS max pour reconnaître une ligne du squelette (px) |
| `CAM_INDEX` | 0 | index du périphérique vidéo (frame grabber de la XC-56) |
| `PLC_IP` | 192.168.0.10 | adresse de la S7-1500 |
| `PLC_RACK`, `PLC_SLOT` | 0, 1 | rack et slot du CPU |
| `PLC_DB`, `PLC_BYTE`, `PLC_BIT` | 100, 0, 0 | bit d'autorisation d'envoi |
| `ERROR_THRESHOLD_PCT` | 10.0 | seuil de correction de l'étape 4 |
| `DEMO` | 1 | sans snap7/sans robot, les appels sont simulés |

## S7-1500

Activer "Permettre l'accès distant (PUT/GET)" dans les propriétés du CPU
(TIA Portal) pour que `python-snap7` puisse lire le bit d'autorisation.
Côté PLC, ce bit peut piloter le démarrage d'un cycle de reprise via les UOP
(PNS/RSR) du robot.

## KAREL + TP (robot) — transport par fichier (option A)

L'option **User Socket Messaging (R648) n'est pas installée** sur ce
contrôleur : pas de socket KAREL. Le dessin transite par un fichier
**`DESSIN.TXT`** que le robot lit **directement sur le PC** via le tag
client FTP `C1:` (serveur `serveur_ftp_cellule.bat`, configuration
dans « Réseau de la cellule ») : `karel/recv_path.kl` lit
`C1:DESSIN.TXT` avec **repli automatique sur `UD1:DESSIN.TXT`**
(clé USB) si le PC est injoignable — le tracé de secours reste
possible sans PC. L'ancien mode `ftp` (dépôt du PC dans `MD:`) ne
fonctionne pas sur ce contrôleur : son serveur FTP intégré refuse
tout login (`530`).

Avant chaque utilisation : **enseigner PR[10]** près du support avec le
stylo — il sert de modèle (configuration du robot) pour tous les points
et **n'est jamais écrasé** (les points du dessin vont dans `PR[74..100]`).
PR occupés par le dessin : PR[9] (approche), PR[10] (modèle), PR[74..100] (points)
— 29 PR au total sur les 33 autorisés ; tous les autres PR de la cellule
(1-8, 11-41, 50, 60-62, 70-73, et les blocs libres 42-49, 51-59, 63-69)
restent disponibles.
Registres R occupés par le dessin : **R[24..28]** — R[24] (compteur FOR),
R[25] (index PR), R[26] (points du lot), R[27] (trajectoires restantes),
R[28] (trajectoires déjà tracées). Les R[1..23] et R[29+] restent
disponibles pour le reste de la cellule.

Programmes à charger sur le robot :

- `karel/recv_path.kl` — lit **un lot par appel** dans `DESSIN.TXT` :
  saute les trajectoires déjà tracées (compteur `R[28]`), charge la
  suivante dans `PR[74]` à `PR[74+n-1]` (`SET_POS_REG`, n ≤ 27), met le nombre
  de points dans `R[26]`, les restantes dans `R[27]`, et incrémente `R[28]`
  (`SET_INT_REG`). Registres du dessin : `R[24..28]`. Garde-fou `MAX_POINTS` = 27 (= `LOT_MAX_POINTS` côté PC) : un lot trop
  grand arrête le dessin avec un message au pendant ; côté PC, les
  trajectoires longues sont découpées en sous-lots automatiquement. Compiler en
  `recv_path.pc` (ktrans / RoboGuide — voir « Compilation ktrans » ci-dessous),
  puis charger le `.pc` sur le contrôleur par la clé USB (FILE → UD1: → LOAD).
- `karel/MAIN.ls` — programme TP de dessin : `R[27]=0`, `R[28]=0`,
  approche `J PR[9]`, puis boucle `LBL[10]` : `CALL RECV_PATH` ;
  si `R[26]=0` le dessin est terminé ; sinon `FOR R[24]=1 TO R[26]` avec
  `L PR[R[25]]` (points dans `PR[74..100]`, 100 mm/s, CNT100 — réduire pour
  les premiers essais).
  À recopier sur le pendant (16 lignes) ou charger si l'option ASCII
  est installée.

Déroulement d'un cycle :

1. PC : déposer l'image, étapes 1 et 2, puis « Envoyer » → `DESSIN.TXT`
   est généré dans `EXPORT_DIR` (`uploads/`, servi par
   `serveur_ftp_cellule.bat` — `TRANSPORT=local`) ;
2. robot : lancer `MAIN` — chaque `CALL RECV_PATH` charge un lot, le TP
   le trace d'un seul trait ; le stylo se lève automatiquement entre les
   formes (les points de remontée à `Z_TRAVEL_MM` sont inclus dans
   chaque lot) ; `MAIN` s'arrête seul quand `DESSIN.TXT` est épuisé.

Si `MAIN` est arrêté en cours de dessin, le relancer reprend le dessin
**depuis le début** (`R[28]` est remis à zéro au démarrage de `MAIN`).

### Serveur FTP du PC et tag `C1:` (mode `local`)

1. **`serveur_ftp_cellule.bat`** : clic droit → **Exécuter en tant
   qu'administrateur** — il installe pyftpdlib, crée les règles
   pare-feu (port 21, passifs 50000-50100, ping ICMP) et sert
   `uploads/` en lecture seule (`fanuc`/`fanuc`). **Laisser la
   fenêtre ouverte** tant que le robot doit lire le dessin ;
2. configurer le tag
 client `C1:` au pendant (MENU → SETUP → Host
   Comm → F1 [TYPE] → Clients → C1 [DETAIL] : protocole **FCTP**,
   Server IP/Hostname `192.168.1.10`, Username `fanuc`, Password
   `fanuc`) et le réseau du robot (voir « Réseau de la cellule ») ;
3. tests : depuis le PC, `curl.exe ftp://192.168.1.10/ -u "fanuc:fanuc"`
   doit lister `DESSIN.TXT` ; au pendant, MENU → FILE → device `C1:` →
   `* (all files)` → [DIR] doit afficher `DESSIN.TXT`.

### Compilation ktrans (V8.30)

- **pas de `%ENVIRONMENT PBCORE`** : `core.ev` (chargé automatiquement,
  nom interne PBCORE) fournit déjà `POST_ERR` — la directive explicite
  échoue avec « program already exists. Name: PBCORE » ;
- **`EXIT` n'existe pas en KAREL** : les boucles sont écrites en `WHILE`
  quittant dès que `status <> 0` ;
- sortie `recv_path.pc` **nommée d'après le fichier source** ; le seul
  warning (« Argument will be passed by value. Id: POS_DATA ») est
  bénin ; charger le `.pc` par la clé USB (FILE → UD1: → LOAD).

Clé USB (alternative `usb`) : la formater via le contrôleur si
nécessaire (MENU → FILE → F5 [UTIL] → FORMAT) ; clés de 32 Mo à 2 Go
en FAT recommandées (cf. cours TPE-B n° 380, § 20.2).

## Page GitHub

Pour publier la page web en statique :

1. Settings → Pages
2. Source : main, dossier `/docs`
3. URL : `https://schadow126.github.io/fanuc-vision-pc/`

La page publiée fonctionne alors en mode démo (sans serveur local, sans robot).

## Sécurité

- Serveur web en réseau local uniquement.
- Premiers essais : vitesse robot réduite, main sur l'arrêt d'urgence.
- `Z_MM` (trace) et `Z_TRAVEL_MM` (déplacement) sont exprimés dans l'UFRAME du
  programme TP : enseigner l'étalonnage caméra dans le même repère
  (`UFRAME_NUM`). La cellule utilise **UFRAME 5 et UTOOL 5** (`UFRAME_NUM=5`,
  `UTOOL_NUM=5` dans `karel/MAIN.ls`).
- `Z_TRAVEL_MM` (-80) est **plus éloigné de 0** que `Z_MM` (-15) : vérifier au
  premier essai que ce « lever de feutre » va bien dans le sens opposé au
  support (sens de l'axe Z de l'UFRAME).
