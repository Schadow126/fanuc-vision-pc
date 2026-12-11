# -*- coding: utf-8 -*-
"""
CODE 3 - Export du dessin vers le R-30iB Mate par FICHIER (option A).

Le controleur n'a pas l'option User Socket Messaging (R648) : pas de
socket KAREL. Le PC ecrit DESSIN.TXT puis le depose sur le controleur :

  - TRANSPORT=local (defaut) : le fichier reste dans EXPORT_DIR et
    est servi par serveur_ftp_cellule.bat (lecture seule) : le robot
    vient le lire par le tag client FTP C1: (recv_path.kl lit
    C1:DESSIN.TXT, avec repli UD1:) ;
  - TRANSPORT=usb : le fichier est copie sur une cle USB (USB_PATH),
    a brancher ensuite sur le port USB du controleur (peripherique
    UD1: ; recv_path.kl y retombe automatiquement) ;
  - TRANSPORT=ftp : depose par ftplib sur le serveur FTP du controleur
    (MD:) - ne fonctionne PAS sur ce controleur (login refuse : 530),
    garde pour reference.

FORMAT DE DESSIN.TXT (ASCII, unites en mm, lignes separees par CR+LF) :

    ligne 1                  : nombre de lots
    pour chaque lot :
        1 ligne              : nombre de points du lot
        n lignes             : "X Y Z W P R"

Chaque FORME est autonome : un point AU-DESSUS de son premier point de
trace (Z_TRAVEL_MM, stylo leve), les points de trace, puis un point de
remontee a Z_TRAVEL_MM. Comme le stylo se leve tout seul aux points a
Z_TRAVEL_MM, un lot peut contenir PLUSIEURS formes (11.12.2026) : le
remplissage s arrete des que la forme suivante ne tiendrait plus dans
LOT_MAX_POINTS points (= les PR reserves au dessin sur le robot,
PR[74..100]) ; une forme plus longue qu un lot entier est DECOUPEE en
lots dont le premier point REPETE le dernier point trace : le stylo se
re-pose exactement sur le trace, sans aucun trou. Le programme TP
(karel/MAIN) charge un lot par CALL RECV_PATH et le trace d une seule
trajectoire continue : moins de lots = moins d appels RECV_PATH (FTP),
donc un dessin nettement plus rapide.
"""
import shutil
from pathlib import Path

import config


def _fmt(pt):
    return "{:.2f} {:.2f} {:.2f} {:.1f} {:.1f} {:.1f}".format(
        pt["x"], pt["y"], pt["z"], pt["w"], pt["p"], pt["r"])


def lots_for(trajs):
    """Regroupe les formes en lots d au plus LOT_MAX_POINTS points.

    Le stylo se leve tout seul aux points a Z_TRAVEL_MM : un lot peut
    donc contenir PLUSIEURS formes. Chaque forme tient entierement dans
    un lot (approche au-dessus de son 1er point + trace + remontee) ;
    le remplissage s arrete avant une forme qui ne rentrait plus. Une
    forme plus longue qu un lot entier est DECOUPEE : le lot suivant
    REPETE son dernier point trace (raccord, sans trou).
    """
    lot_max = max(int(config.LOT_MAX_POINTS), 3)
    lots, lot = [], []

    def _haut(pt):
        haut = dict(pt)
        haut["z"] = config.Z_TRAVEL_MM
        return haut

    for traj in trajs:
        trace = list(traj["points"])
        if not trace:
            continue
        debut = 0
        while debut < len(trace):
            fin = min(debut + lot_max - 2, len(trace))
            forme = list(trace[debut:fin])
            if debut == 0:
                forme = [_haut(trace[0])] + forme
            if fin >= len(trace):
                forme = forme + [_haut(trace[-1])]
            # la forme ne rentre pas dans la place restante ? lot suivant
            if lot and len(lot) + len(forme) > lot_max:
                if lot[-1]["z"] != config.Z_TRAVEL_MM and len(lot) < lot_max:
                    lot.append(_haut(lot[-1]))   # remontee avant fermeture
                lots.append(lot)
                lot = []
            lot.extend(forme)
            debut = fin if fin >= len(trace) else fin - 1   # raccord repete
    if lot:
        lots.append(lot)
    return lots


def dessin_txt(trajs):
    """Construit le contenu ASCII complet de DESSIN.TXT."""
    lot_max = max(int(config.LOT_MAX_POINTS), 3)
    lots = lots_for(trajs)
    lignes = [str(len(lots))]
    for lot in lots:
        if len(lot) > lot_max:
            raise ValueError("lot de " + str(len(lot))
                             + " points > LOT_MAX_POINTS (" + str(lot_max) + ")")
        lignes.append(str(len(lot)))
        lignes.extend(_fmt(p) for p in lot)
    return "\r\n".join(lignes) + "\r\n"


frame_for = dessin_txt  # compatibilite : ancien nom de la fonction


def _depose_ftp(chemin):
    """Depose le fichier par FTP sur le controleur, dans le MD:."""
    import ftplib
    ftp = ftplib.FTP(config.ROBOT_IP, timeout=config.SOCKET_TIMEOUT)
    try:
        ftp.login(config.FTP_USER, config.FTP_PASS)
        for rep in ("md:", "MD:"):   # device MD: du controleur
            try:
                ftp.cwd(rep)
                break
            except ftplib.error_perm:
                continue             # compte deja a la racine ? on tente tel quel
        with open(chemin, "rb") as f:

            ftp.storbinary("STOR " + config.DESSIN_FILE, f)
    finally:
        ftp.quit()


def send_path(trajs):
    """Genere DESSIN.TXT puis le depose (usb ou ftp) ; message de retour."""
    fichier = Path(config.EXPORT_DIR) / config.DESSIN_FILE
    fichier.parent.mkdir(parents=True, exist_ok=True)
    fichier.write_bytes(dessin_txt(trajs).encode("ascii"))
    if config.DEMO:
        return "DEMO : " + str(fichier) + " genere (pas de depot)"
    try:
        if config.TRANSPORT == "local":
            return (str(fichier) + " pret dans " + str(fichier.parent)
                    + " : le robot le lit via C1: (serveur_ftp_cellule.bat)")
        if config.TRANSPORT == "ftp":
            _depose_ftp(str(fichier))
            return ("DESSIN.TXT depose par FTP sur " + config.ROBOT_IP
                    + " (fichier dans MD:)")
        if config.TRANSPORT == "usb":
            cible = Path(config.USB_PATH) / config.DESSIN_FILE
            shutil.copyfile(str(fichier), str(cible))
            return (str(cible) + " pret : brancher la cle sur le port USB "
                    "du controleur (UD1:)")
        return str(fichier) + " genere (TRANSPORT inconnu : " + config.TRANSPORT + ")"
    except OSError:
        raise
    except Exception as exc:  # ftplib etc. -> meme type d'erreur pour app.py
        raise OSError(str(exc))
