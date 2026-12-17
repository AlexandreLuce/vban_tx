# VBAN TX — émetteur audio réseau ESP32-S3 + WM8782S

[![Dernière version](https://img.shields.io/github/v/release/AlexandreLuce/vban_tx?label=version)](https://github.com/AlexandreLuce/vban_tx/releases/latest)
[![Licence : MIT](https://img.shields.io/github/license/AlexandreLuce/vban_tx?label=licence)](LICENSE)
[![ESP-IDF 5.5](https://img.shields.io/badge/ESP--IDF-5.5-E7352C?logo=espressif&logoColor=white)](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32s3/index.html)

Numérise une entrée ligne stéréo avec un convertisseur WM8782S et la diffuse sur le réseau au format
[VBAN](https://vb-audio.com/Voicemeeter/vban.htm) (Voicemeeter et récepteurs compatibles) :
**96 kHz, 24 bits, stéréo**.

## Matériel

- ESP32-S3-DevKitC-1 v1.0, module N16R8 (flash 16 Mo, PSRAM 8 Mo octale)
- Carte ADC WM8782S avec oscillateur à quartz 24,576 MHz
- Module Ethernet W5500 (facultatif : Wi-Fi sinon)

### Câblage

![Schéma de câblage : carte ADC WM8782S, ESP32-S3-DevKitC-1 et W5500](docs/cablage.svg)

| Carte ADC   | ESP32-S3                                   |
|-------------|--------------------------------------------|
| 24.576MHz   | MCLK de la carte ADC **et** GPIO4          |
| BICK        | GPIO5                                      |
| LRCK        | GPIO6                                      |
| DATA        | GPIO7                                      |
| DGND, GND   | GND                                        |
| VCC         | 5V si la carte a un régulateur, sinon 3V3  |

| W5500 | MISO | MOSI | SCLK | CS | INT | RST |
|-------|------|------|------|----|-----|-----|
| GPIO  | 13   | 11   | 12   | 10 | 14  | 9   |

L'horloge vient toujours du quartz de la carte ADC. Au démarrage, le programme détecte si le WM8782S
est maître (il fournit BICK/LRCK) ou esclave (l'ESP32 les tire du quartz reçu sur GPIO4).

### Masses, filtrage et découplage

- **Ne pas séparer DGND et GND** (ni résistance, ni ferrite entre elles). La fiche technique du WM8782
  demande de relier AGND et DGND au plus près de la puce, avec un écart toujours inférieur à 0,3 V ; la
  carte le fait en général. Vérifier au multimètre, carte hors tension : s'il y a continuité entre DGND
  et GND, elles sont déjà reliées, il suffit de les mener toutes deux au GND de l'ESP32. Sinon, c'est le
  GND de l'ESP32 qui fait la jonction. Couper la masse forcerait le courant de retour des horloges à
  passer par l'entrée audio : plus de bruit.
- Faire courir DGND le long de BICK, LRCK, DATA et 24.576MHz (chemin de retour, petite boucle).
- Fils courts (moins de 10 cm), torsadés avec une masse si possible.

| Où                                   | Quoi                                                         | Pourquoi                                                                 |
|--------------------------------------|--------------------------------------------------------------|--------------------------------------------------------------------------|
| Alimentation VCC de la carte ADC     | Perle de ferrite (ou 4,7–10 Ω) en série, puis 47–100 µF + 100 nF côté carte | Bruit du 5 V USB, appels de courant du Wi-Fi et du W5500. Avec une résistance, garder assez de tension pour le régulateur de la carte. |
| 24.576MHz, BICK, LRCK, DATA          | Résistance série de 33 à 100 Ω, côté émetteur du signal      | Moins de suroscillations et de rayonnement vers la partie analogique     |
| Lignes d'horloge                     | **Aucun** condensateur                                       | Un filtre RC arrondit les fronts et ajoute de la gigue                   |
| Découplage du WM8782 (VMID, AVDD, DVDD) | 10 µF + 100 nF au plus près de la puce                    | Normalement déjà présent sur la carte                                    |

Les résistances série se placent côté émetteur : sur la carte ADC pour 24.576MHz et DATA, et aussi
pour BICK et LRCK quand le WM8782S est maître. S'il est esclave, BICK et LRCK sortent de l'ESP32 :
leurs résistances vont alors côté ESP32.

- La masse de la source audio va sur la masse de l'entrée de la carte, pas sur l'ESP32. Un ronflement
  à 50 Hz signale une boucle de masse (source, PC, USB) : alimentation séparée ou isolateur USB.
- Préférer l'Ethernet au Wi-Fi : les rafales d'émission Wi-Fi bruitent l'alimentation.

## Fonctions

- Réseau : Ethernet prioritaire, puis Wi-Fi, puis point d'accès de configuration `VBAN-TX-SETUP`
- Page web (`http://vban-tx.local`) : vumètre en direct, statistiques, configuration avec recherche des
  réseaux Wi-Fi voisins, légende de la LED avec l'état courant, mise à jour OTA
- LED RGB intégrée (GPIO48) : état complet par code couleur ([voir ci-dessous](#led-détat)), luminosité
  réglable et extinction depuis la page web
- Contrôle de la fréquence d'échantillonnage réelle, détection d'écrêtage et d'ADC muet

<table>
<tr>
<td valign="top"><img src="docs/interface.png" width="560" alt="Interface web sur ordinateur : vumètre, statistiques du flux, configuration avec recherche des réseaux Wi-Fi, mise à jour OTA"></td>
<td valign="top"><img src="docs/interface_mobile.png" width="220" alt="Interface web sur téléphone"></td>
</tr>
<tr><td align="center"><em>Ordinateur</em></td><td align="center"><em>Téléphone</em></td></tr>
</table>

*Interface web (ici en Ethernet, après un clic sur « Rechercher » dans la partie Wi-Fi).*

Page web : identifiant `admin`, mot de passe `vban-admin` par défaut (à changer depuis la page ;
bouton BOOT maintenu 5 s pour le rétablir).

### LED d'état

Par ordre de priorité : quand plusieurs états sont vrais en même temps, le premier de la liste l'emporte.
La page web reprend cette légende et surligne l'état courant, dont la pastille est la seule à s'animer
(clignotement ou éclair, comme la LED).

| Couleur | Signification |
|---|---|
| 🟣 violet clignotant rapide | Mise à jour du firmware en cours |
| 🟣 violet fixe | Mise à jour réussie, redémarrage |
| 🔴 rouge fixe 3 s | Mise à jour refusée ou échouée |
| ⚪ blanc fixe 2 s | Mot de passe de la page rétabli (bouton BOOT maintenu 5 s) |
| ⚪ blanc clignotant rapide | Bouton BOOT enfoncé |
| 🔴 rouge clignotant rapide | WM8782S muet : aucun signal depuis 2 s (horloge, DATA, alimentation) |
| 🔴 éclair rouge | Écrêtage : niveau d'entrée trop fort (rouge continu si saturation permanente), toujours au maximum |
| 🟡 éclair jaune | Paquets perdus alors que le réseau est connecté |
| 🟢 vert fixe | Ethernet connecté, flux émis |
| 🟢 vert clignotant lent | Câble Ethernet branché, attente d'une adresse (DHCP) |
| 🔵 bleu fixe | Wi-Fi connecté, flux émis |
| 🔵 bleu clignotant lent | Connexion Wi-Fi en cours |
| 🟠 orange clignotant lent | Point d'accès de configuration `VBAN-TX-SETUP` (`http://192.168.4.1`) |
| ⚪ blanc fixe | Démarrage, recherche du réseau |

Clignotement rapide : 4 fois par seconde ; lent : une fois par seconde.

Réglages de la carte *LED d'état* de la page web, appliqués aussitôt et conservés après un redémarrage :

- **Luminosité** : curseur de 1 à 100 %, 5 % par défaut. Le curseur à 100 % correspond à 50 % de la
  puissance de la LED : au-delà, elle éblouit. Seul l'éclair rouge d'écrêtage n'en tient pas compte : il
  est toujours au maximum (curseur à 100 %, soit 50 % de la puissance), pour rester visible même avec la
  LED réglée au plus bas.
- **Éteindre la LED** : interrupteur *Allumée / Éteinte*. LED éteinte, seul l'appui sur BOOT l'allume
  encore, pour confirmer le retour au mot de passe par défaut. La page continue d'afficher l'état courant.

## Exemple : écoute dans Music Assistant

[Music Assistant](https://music-assistant.io) (seul ou dans Home Assistant) reçoit le flux grâce à son
extension [VBAN Receiver](https://music-assistant.io/plugins/vban-receiver/) : l'entrée de la carte
ADC devient une « source en direct » jouable sur n'importe quelle enceinte gérée par Music Assistant
(platine vinyle, lecteur CD, tuner...).

Dans l'exemple, l'émetteur a l'adresse `192.168.1.38` et le serveur Music Assistant `192.168.1.10`.

### 1. Côté émetteur (page web `http://vban-tx.local`)

| Champ                 | Valeur                                                |
|-----------------------|-------------------------------------------------------|
| Adresse IP du récepteur | adresse du serveur Music Assistant : `192.168.1.10` |
| Port UDP              | `6980`                                                |
| Nom du flux           | `ESP32_96K`                                           |

Puis **Enregistrer**. Donner à l'émetteur une adresse fixe : réservation DHCP dans la box ou le
routeur, car Music Assistant filtre les paquets sur l'adresse IP de l'émetteur.

### 2. Côté Music Assistant

*Paramètres → Plugins → Ajouter un plugin → VBAN Receiver* (*Settings → Plugins → Add a plugin*), puis :

| Champ                                   | Valeur          | Remarque                                            |
|-----------------------------------------|-----------------|-----------------------------------------------------|
| Receiver: UDP Port                      | `6980`          | même port que sur l'émetteur                        |
| Sender: VBAN Stream Name                | `ESP32_96K`     | identique au nom du flux, majuscules comprises      |
| Sender: VBAN Sender hostname/IP address | `192.168.1.38`  | adresse IP de l'émetteur (affichée sur sa page web, encadré *Appareil*) |
| PCM audio format                        | `S24LE`         | 24 bits (`S16LE` si le firmware est compilé avec `VBAN_BITS 16`) |
| PCM sample rate                         | `96000`         | `SAMPLE_RATE` du firmware                           |
| Channels                                | `2`             | stéréo                                              |
| Receiver: Bind to IP/interface (avancé) | `0.0.0.0`       | toutes les interfaces                               |

Le format, la fréquence et le nombre de canaux doivent correspondre exactement à l'émetteur, sinon
rien n'est joué (Music Assistant ne lit pas ces informations dans les paquets).

<p align="center"><img src="docs/music_assistant.png" width="420" alt="Fenêtre de configuration de VBAN Receiver dans Music Assistant : port 6980, flux ESP32_96K, émetteur 192.168.1.38, S24LE, 96000 Hz, 2 canaux"></p>

<p align="center"><em>Configuration de VBAN Receiver dans Music Assistant</em></p>

### 3. Écouter

Dans Music Assistant, choisir l'enceinte, ouvrir **Sources en direct** (*Live sources*) et sélectionner
**VBAN Receiver**. La source ne peut être jouée que sur une enceinte (ou un groupe) à la fois ; tant
qu'aucune enceinte ne l'utilise, les paquets reçus sont ignorés.

### En cas de problème

- **Pas de son** : vérifier sur la page de l'émetteur que *Envoyés* augmente et que le vumètre bouge ;
  puis le nom du flux (sensible à la casse), l'adresse IP de l'émetteur et les réglages de format.
- **Music Assistant dans Docker** (hors module complémentaire Home Assistant) : utiliser
  `network_mode: host`, ou au moins publier le port `6980/udp`.
- **Coupures ou craquements** : le flux pèse environ 4,8 Mbit/s en 96 kHz / 24 bits. Préférer
  l'Ethernet pour l'émetteur comme pour le serveur ; en Wi-Fi, un réseau chargé peut perdre des paquets
  (compteur *Perdus* de la page web : pertes côté émetteur).
- La latence dépend surtout de l'enceinte de sortie : convient à l'écoute de musique, pas à la
  synchronisation avec une image.

## Compilation

ESP-IDF 5.5 :

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

Les réglages principaux (`SAMPLE_RATE`, `VBAN_BITS`, broches, `LED_GPIO`) sont en tête de `main/main.c`.
Mise à jour sans câble : page web → *Mise à jour du firmware* → `build/vban_tx.bin`
(augmenter `PROJECT_VER` dans `CMakeLists.txt` avant).

## Licence

[MIT](LICENSE) © 2026 Alexandre Luce
