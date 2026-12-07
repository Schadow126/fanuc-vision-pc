@echo off
rem ============================================================
rem  Serveur FTP du PC vision - Cellule de dessin robotique
rem  Sert le dossier "uploads" du projet (ou DESSIN.TXT est ecrit)
rem  Le robot vient lire DESSIN.TXT via le tag client FTP C1:
rem  Compte : fanuc / fanuc - Port 21 - Lecture seule
rem  Ports passifs fixes : 50000-50100 (regles pare-feu incluses)
rem  >>> LANCER EN ADMINISTRATEUR (clic droit) pour le pare-feu <<<
rem ============================================================
title Serveur FTP cellule dessin (fanuc/fanuc, port 21)
echo.
echo === Adresse IPv4 de ce PC (le robot lit via 192.168.1.10 : tag C1:) ===
ipconfig | findstr /i "IPv4"
echo.
echo Installation/mise a jour de pyftpdlib...
python -m pip install --quiet pyftpdlib
echo.
echo === Regles pare-feu (necessite ADMINISTRATEUR) ===
netsh advfirewall firewall add rule name="FTP cellule dessin" dir=in action=allow protocol=TCP localport=21
netsh advfirewall firewall add rule name="FTP cellule dessin (passif)" dir=in action=allow protocol=TCP localport=50000-50100
netsh advfirewall firewall add rule name="FTP cellule dessin (ping)" protocol=icmpv4:8,any dir=in action=allow
echo (si "Ok." n apparait pas ci-dessus : fermez, clic droit sur ce .bat, Executer en tant qu'administrateur)
echo.
echo Serveur FTP demarre sur le port 21 - dossier servi :
echo   %~dp0uploads
echo.
echo Compte : fanuc / fanuc  (lecture seule)
echo Ports passifs : 50000-50100
echo Laissez cette fenetre OUVERTE. Ctrl+C pour arreter.
echo.
python -m pyftpdlib -p 21 -u fanuc -P fanuc -d "%~dp0uploads" -r 50000-50100
if errorlevel 1 (
  echo Option -r non supportee par cette version : demarrage sans ports passifs fixes.
  python -m pyftpdlib -p 21 -u fanuc -P fanuc -d "%~dp0uploads"
)
pause
