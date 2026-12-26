# Firmware de la tête (ESP32)

`suivi_fluide/suivi_fluide.ino` : programme de l'ESP32 qui pilote les deux servos
de la tête. Le Pi envoie une cible « bas,haut » par l'USB ; l'ESP32 y amène la tête
50 fois par seconde, avec vitesse et accélération limitées, et renvoie sa position
(« P,temps_ms,bas,haut »). Côté Pi : nœud `tourelle` du paquet `argos_base`.

Protocole, réglages et mesures : [essais/tourelle/README.md](../../essais/tourelle/README.md)
(essai 4). Compiler et téléverser : [essais/raspberry/README.md](../../essais/raspberry/README.md),
« Téléverser le programme de l'ESP32 depuis le Pi ».
