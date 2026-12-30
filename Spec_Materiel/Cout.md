# Coûts réels

Achats réels, comparés à l'estimation de référence `docs/MATERIEL.md` (non modifiée),
pour documenter la stratégie d'achat. Montants en dollars canadiens.
Factures conservées hors du dépôt.

## Achats

États : Commandé, Reçu, Testé (monté et validé sur le robot, voir `docs/ETAPES.md` et `docs/JOURNAL.md`).

| Date | Article | Vendeur | Prix | Livraison | Taxes | Total | État | Fiche produit |
|---|---|---|---|---|---|---|---|---|
| ? | Raspberry Pi 5 8 Go (250,00) + boîtier HighPi Pro 5S, sans ventilateur (14,45) | PiShop.ca | 264,45 | 13,92 | 41,68 | 320,05 | Testé | [Raspberry Pi 5](https://www.raspberrypi.com/products/raspberry-pi-5/) |
| 2026-11-02 | Active Cooler (7,15) + microSD Raspberry Pi 128 Go A2 (52,95), ajoutés à la commande précédente | PiShop.ca | 60,10 | 0,00 | 9,00 | 69,10 | Testé | [Active Cooler](https://www.raspberrypi.com/products/active-cooler/), [microSD](https://www.raspberrypi.com/products/sd-cards/) |
| 2026-11-01 | Châssis Yahboom 2WD avec batterie : 2 moteurs 520 à encodeur (12 V, 1:40, 300 tr/min), cadre aluminium, roues 65 mm, 2 roulettes, batterie 12 V 4 400 mAh + chargeur 12 V 2 A, carte MSPM0 + carte d'extension + module pilote 4 moteurs à encodeur (YB-ESF01, STM32) | Amazon.ca, Yahboom | 119,00 | 0,00 | 0,00 | 119,00 | Testé | [Châssis](https://category.yahboom.net/products/smart-robot-car-chassis-kit), [module pilote](https://category.yahboom.net/products/quad-md-module) |
| 2026-11-01 | Tourelle Yahboom 2DOF Basic : caméra USB 2 MP, 2 servos YB-SG90, lumière LED | Amazon.ca, Yahboom (même commande) | 54,63 | 20,00 | 0,00 | 74,63 | Testé | |
| 2026-11-02 | LiDAR Slamtec RPLIDAR C1 (avec adaptateur USB) | Amazon.ca, Waveshare | 93,99 | 0,00 (gratuite) | 14,08 | 108,07 | Testé | [RPLIDAR C1](https://www.slamtec.com/en/C1) |
| 2026-11-02 | Convertisseur 12 V vers 5 V 5 A USB-C, AirheadStorm (entrée 8-32 V) | Amazon.ca, Sengying | 11,74 (12,49 moins promotion 0,75) | 2,29 | 0,00 | 14,03 | Testé | |
| | **Total** | | | | | **704,88** | | |

## Comparaison avec l'estimation

Les prix de `docs/MATERIEL.md` sont hors taxes et hors livraison ; la colonne « Réel » est
le total payé. Taxes de la deuxième commande PiShop.ca (Active Cooler et microSD)
réparties au prorata (14,975 %).

| Poste de `docs/MATERIEL.md` | Estimé | Réel | Remarque |
|---|---|---|---|
| Pi 5 8 Go + refroidisseur | ~252 | 328,27 | Pi seul : 250,00 hors taxes et livraison (estimé ~245). Boîtier HighPi Pro 5S en plus (14,45), sans ventilateur, d'où l'Active Cooler (7,15, soit 8,22 taxes comprises) |
| Carte microSD | ~20 (64 Go) | 60,88 | 128 Go A2 officielle Raspberry Pi (52,95 hors taxes) |
| Base roulante + batterie 3S et chargeur | ~150 à 235 | 119,00 | Kit complet moins cher que les pièces séparées. Son module pilote 4 moteurs à encodeur (YB-ESF01, STM32) pilote les moteurs (décision du 2026-11-13, `docs/JOURNAL.md`, section 4, « Décision moteurs ») : il remplace la Waveshare (~39 $ évités). La carte d'extension MSPM0 du kit ne sert pas |
| LiDAR RPLIDAR C1 | ~80 USD (~112) | 108,07 | 93,99 hors taxes, livraison gratuite |
| Convertisseur 12 V vers 5 V 5 A | ~15 à 25 | 14,03 | |
| Caméra + tourelle | non estimé (« Plus tard ») | 74,63 | Ajout |
