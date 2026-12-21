"""Tests de la page web : un vrai navigateur contre le robot factice (sans ROS).

Ce que l'utilisateur fait (cliquer, tenir une touche, recharger) et ce qu'il doit
voir (toast, témoin de santé, étiquette, bandeau), y compris en panne : ESP32
muet, répartiteur arrêté, liaison coupée. Chaque commande doit finir par dire ce
qu'elle est devenue : jamais de silence.

Lancement (depuis la racine du dépôt) :
  python -m pip install playwright pytest websockets pyyaml pillow
  python -m pytest src/argos_web/test/test_page.py
Navigateur : Chrome ou Edge déjà installés (sinon : python -m playwright install chromium).
À lancer seul (pas dans la même commande que les tests d'argos_mission : le robot
factice remplace rclpy pour tout le processus).
"""
import math
import os
import re
import sys
import time

import pytest

sync_api = pytest.importorskip('playwright.sync_api')
expect = sync_api.expect

sys.path.insert(0, os.path.dirname(__file__))
import robot_factice as rf  # noqa: E402

PORT = 18080                  # la page ; rosbridge et caméra : 9090 et 8081 (fixés par la page)
URL = f'http://localhost:{PORT}/'
LONG = 15000                  # ms : attente d'un témoin de santé (sonde de la tête : ~8 s)


# =============================================================================
# Montage : un robot factice et un navigateur pour tout le fichier
# =============================================================================

@pytest.fixture(scope='module')
def factice():
    robot = rf.demarrer(port_page=PORT, silencieux=True)
    yield robot
    robot.arreter()


@pytest.fixture(scope='module')
def navigateur():
    with sync_api.sync_playwright() as p:
        nav = None
        for canal in ('chrome', 'msedge', None):
            try:
                nav = p.chromium.launch(channel=canal) if canal else p.chromium.launch()
                break
            except Exception:  # navigateur absent : on essaie le suivant
                continue
        if nav is None:
            pytest.skip('aucun navigateur Chromium (python -m playwright install chromium)')
        yield nav
        nav.close()


def menu_veille(page):
    """Menu ⏻ de l'en-tête, puis « Veille »."""
    page.click('#btn-alimentation')
    page.click('#btn-veille')


def remettre_en_etat(factice):
    """Plus aucune panne, robot au repos : chaque test part du même état."""
    factice.esp32.muet = factice.esp32.bloque = False
    factice.rosbridge.bloque = False
    factice.corps.amcl_repond = True
    factice.corps.nav_active = True
    factice.repartiteur_suspendu.clear()
    factice.regard.mode = 'suit'
    factice.bus.publier('/argos/commande', rf.Msg(data='repos'))


@pytest.fixture
def page(factice, navigateur):
    remettre_en_etat(factice)
    contexte = navigateur.new_context(viewport={'width': 1400, 'height': 900})
    onglet = contexte.new_page()
    erreurs = []
    onglet.on('pageerror', lambda e: erreurs.append(f'{e}\n{e.stack}'))
    onglet.on('console', lambda m: erreurs.append(m.text) if m.type == 'error' else None)
    onglet.goto(URL + '#service')
    attendre_robot(onglet)
    expect(onglet.locator('#etiquette-etat')).to_have_text('REPOS')
    yield onglet
    contexte.close()
    assert erreurs == [], 'erreurs JavaScript dans la page :\n' + '\n'.join(erreurs)


# =============================================================================
# Outils
# =============================================================================

def attendre_robot(page):
    """Page reliée et robot qui répond (santé reçue récemment)."""
    expect(page.locator('body')).not_to_have_class(
        re.compile('deconnecte|robot-attente|robot-muet'), timeout=8000)


def toast(page, titre):
    """Le dernier toast de cette commande."""
    return page.locator('.toast', has=page.locator('strong', has_text=titre)).last


def attendre_toast(page, titre, statut, texte=None, timeout=8000):
    t = toast(page, titre)
    expect(t).to_have_attribute('data-statut', statut, timeout=timeout)
    if texte:
        expect(t).to_contain_text(texte)
    return t


def temoin(page, nom):
    return page.locator(f'#sante .temoin[data-nom="{nom}"]')


def montrer(page, role):
    page.locator('#onglets button', has_text=re.compile(role, re.I)).click()


def ouvrir_details(page, titre):
    """Ouvre un bloc repliable (« Points », « Réglages ») s'il est fermé."""
    bloc = page.locator('details', has=page.locator('summary', has_text=re.compile(titre, re.I)))
    if not bloc.evaluate('b => b.open'):
        bloc.locator('summary').click()
    return bloc


def confirmer(page, bouton):
    dialogue = page.locator('.dialogue')
    expect(dialogue).to_be_visible()
    dialogue.locator('button', has_text=bouton).click()
    expect(dialogue).to_have_count(0)


def ecran(page, canvas, x, y):
    """Coordonnées dans la fenêtre d'un point de la carte (mètres), même calcul que carte.js."""
    return page.evaluate("""async ([id, x, y]) => {
      const { robot } = await import('/noyau/robot.js');
      const c = document.getElementById(id), i = robot.carte.info;
      const e = Math.min(c.width / i.width, c.height / i.height);
      const dx = (c.width - i.width * e) / 2, dy = (c.height - i.height * e) / 2;
      const px = dx + ((x - i.origin.position.x) / i.resolution) * e;
      const py = dy + (i.height - (y - i.origin.position.y) / i.resolution) * e;
      const r = c.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
      return [r.left + px / dpr, r.top + py / dpr];
    }""", [canvas, x, y])


def placer(page):
    """Place le robot sur le point « base », regard vers +x."""
    base = page.evaluate("async () => (await import('/noyau/robot.js')).robot.points.base")
    page.click('#btn-placer')
    x0, y0 = ecran(page, 'service-canvas', base['x'], base['y'])
    x1, y1 = ecran(page, 'service-canvas', base['x'] + 1.0, base['y'])
    page.mouse.move(x0, y0)
    page.mouse.down()
    page.mouse.move(x1, y1, steps=5)
    page.mouse.up()
    attendre_toast(page, 'Placer le robot', 'ok')
    expect(temoin(page, 'Placé')).to_have_attribute('data-niveau', 'ok', timeout=5000)


def tenir(page, touche, duree=0.6):
    page.keyboard.down(touche)
    time.sleep(duree)
    page.keyboard.up(touche)


def prendre_les_commandes(page):
    montrer(page, 'manuel')
    page.click('#btn-prendre')
    attendre_toast(page, 'Prendre les commandes', 'ok')
    expect(page.locator('#voile-manuel')).to_be_hidden()


# =============================================================================
# Tests (dans l'ordre : sans placement d'abord, puis robot placé)
# =============================================================================

def test_sante_au_chargement(page):
    for nom in ('Liaison', 'Robot', 'Roues', 'LiDAR', 'Tête'):
        expect(temoin(page, nom)).to_have_attribute('data-niveau', 'ok', timeout=LONG)
    expect(page.locator('#bandeau-liaison')).to_be_hidden()
    # Processeur et température, en petit à côté des témoins.
    expect(page.locator('#sante .mesures')).to_have_text('CPU 23 % · 51 °C')
    # Le détail s'ouvre et dit quoi faire.
    page.click('#sante')
    expect(page.locator('#sante-detail')).to_be_visible()
    expect(page.locator('#sante-detail')).to_contain_text('ESP32 de la tête répond')
    expect(page.locator('#sante-detail')).to_contain_text('Part du Pi utilisée')
    page.keyboard.press('Escape')
    expect(page.locator('#sante-detail')).to_be_hidden()


def test_destination_refusee_sans_placement_est_dite(page):
    page.click('#btn-base')
    t = toast(page, 'Retour à la base')
    expect(t).to_have_attribute('data-statut', re.compile('refus|erreur'), timeout=8000)
    expect(t).to_contain_text('placer')
    # Le toast propose le geste qui répare : placer le robot.
    t.locator('button.action', has_text='Placer le robot').click()
    expect(t).to_have_count(0)
    expect(page.locator('#btn-placer')).to_have_text('Annuler le placement')
    page.click('#btn-placer')


def test_dialogue_annule_par_echap(page, factice):
    commandes = factice.bus.espionner('/argos/commande')
    avant = len(commandes)
    montrer(page, 'cartographie')
    page.click('#btn-cartographier')
    expect(page.locator('.dialogue')).to_be_visible()
    page.keyboard.press('Escape')
    expect(page.locator('.dialogue')).to_have_count(0)
    time.sleep(0.5)
    assert len(commandes) == avant, 'une commande est partie malgré « Annuler »'
    expect(page.locator('.toast')).to_have_count(0)


def test_placer_le_robot(page, factice):
    placer(page)
    assert factice.corps.place


def test_robot_perdu_dit_par_le_temoin_localisation(page, factice):
    r = factice.repartiteur.sante
    mesurer = r.mesurer_localisation
    try:
        # Mesures factices (pas de vrai LiDAR) : bien placé, puis perdu.
        r.mesurer_localisation = lambda _m: setattr(r, 'localisation', 91)
        expect(temoin(page, 'Localisation')).to_have_attribute('data-niveau', 'ok', timeout=LONG)
        r.mesurer_localisation = lambda _m: setattr(r, 'localisation', 48)
        expect(temoin(page, 'Localisation')).to_have_attribute('data-niveau', 'attention',
                                                               timeout=LONG)
        page.click('#sante')
        expect(page.locator('#sante-detail')).to_contain_text('se croit peut-être ailleurs')
        page.keyboard.press('Escape')
    finally:
        r.mesurer_localisation = mesurer
        r.localisation = None


def test_navigation_inactive_redemarree_depuis_le_toast(page, factice):
    # Robot placé, mais Nav2 resté inactif (vu sur le vrai robot le 2026-12-03).
    factice.corps.nav_active = False
    expect(temoin(page, 'Navigation')).to_have_attribute('data-niveau', 'attention', timeout=8000)
    page.locator('#points-appel button', has_text='couloir').click()
    t = toast(page, 'Aller à couloir')
    expect(t).to_have_attribute('data-statut', re.compile('refus|erreur'), timeout=10000)
    t.locator('button.action', has_text='Redémarrer la navigation').click()
    attendre_toast(page, 'Redémarrer la navigation', 'ok', timeout=10000)
    expect(temoin(page, 'Navigation')).to_have_attribute('data-niveau', 'ok', timeout=8000)
    page.locator('#points-appel button', has_text='couloir').click()
    attendre_toast(page, 'Aller à couloir', 'ok')
    menu_veille(page)
    attendre_toast(page, 'Veille', 'ok')


def test_appel_puis_arrivee(page, factice):
    page.locator('#points-appel button', has_text='couloir').click()
    attendre_toast(page, 'Aller à couloir', 'ok', 'part vers couloir')
    expect(page.locator('#etiquette-etat')).to_have_text('APPEL')
    expect(page.locator('#bloc-en-cours')).to_be_visible()
    # Le corps simulé roule à 1 m/s : arrivée en quelques secondes.
    expect(page.locator('#etiquette-etat')).not_to_have_text('APPEL', timeout=30000)
    expect(page.locator('#journal')).to_contain_text('couloir')


def ramener_a_la_base(page, factice):
    """Robot posé sur « base » : les appels suivants ont un vrai trajet à faire."""
    base = page.evaluate("async () => (await import('/noyau/robot.js')).robot.points.base")
    with factice.corps.verrou:
        factice.corps.x, factice.corps.y = base['x'], base['y']


def test_commandes_rapprochees_aucune_perdue(page, factice):
    ramener_a_la_base(page, factice)
    # Deux appels dans le même instant : avant, le premier était perdu sans un mot.
    page.evaluate("""() => {
      const boutons = [...document.querySelectorAll('#points-appel button')];
      boutons.find(b => b.textContent === 'salon').click();
      boutons.find(b => b.textContent === 'couloir').click();
    }""")
    attendre_toast(page, 'Aller à salon', 'ok')
    attendre_toast(page, 'Aller à couloir', 'ok')
    expect(page.locator('#etiquette-etat')).to_have_text('APPEL')
    expect(page.locator('#en-cours-titre')).to_contain_text('couloir')


def test_veille_depuis_l_entete_arrete_le_trajet(page, factice):
    ramener_a_la_base(page, factice)
    page.locator('#points-appel button', has_text='salon').click()
    attendre_toast(page, 'Aller à salon', 'ok')
    menu_veille(page)
    attendre_toast(page, 'Veille', 'ok')
    expect(page.locator('#etiquette-etat')).to_have_text('VEILLE')


def test_veille_puis_reveil(page, factice):
    placer(page)
    factice.bus.publier('/argos/commande', rf.Msg(data='veille'))
    expect(page.locator('#etiquette-etat')).to_have_text('VEILLE', timeout=LONG)
    # Navigation et LiDAR arrêtés exprès : pas en panne.
    for nom in ('Navigation', 'LiDAR', 'Roues'):
        expect(temoin(page, nom)).to_have_attribute('data-niveau', 'ok', timeout=LONG)
    page.click('#sante')
    expect(page.locator('#sante-detail')).to_contain_text('économiser la batterie')
    page.keyboard.press('Escape')
    factice.bus.publier('/argos/commande', rf.Msg(data='repos'))    # toute commande réveille
    expect(page.locator('#etiquette-etat')).to_have_text('REPOS', timeout=LONG)


def test_menu_alimentation_reveiller_redemarrer_eteindre(page, factice):
    placer(page)
    menu_veille(page)
    attendre_toast(page, 'Veille', 'ok')
    page.click('#btn-alimentation')
    expect(page.locator('#btn-veille')).to_have_text('Réveiller')
    page.click('#btn-veille')
    attendre_toast(page, 'Réveiller', 'ok')
    expect(page.locator('#etiquette-etat')).to_have_text('REPOS')
    # Éteindre : confirmation demandée ; annulée, rien n'est envoyé.
    page.click('#btn-alimentation')
    page.click('#btn-eteindre')
    page.keyboard.press('Escape')
    page.click('#btn-alimentation')
    page.click('#btn-redemarrer-robot')
    page.locator('.dialogue button', has_text='Redémarrer').click()
    attendre_toast(page, 'Redémarrer le robot', 'ok', 'redémarre')
    page.click('#btn-alimentation')
    page.click('#btn-eteindre')
    page.locator('.dialogue button', has_text='Éteindre').click()
    attendre_toast(page, 'Éteindre le robot', 'ok', "s'éteint")
    assert rf.ORDRES_SYSTEME == ['redemarrer', 'eteindre']    # pas l'éteindre annulé


def test_points_ajout_patrouille_suppression(page):
    ouvrir_details(page, 'points')
    page.fill('#nom-point', 'essai page')            # espace remplacé par « _ »
    expect(page.locator('#nom-point')).to_have_value('essai_page')
    page.click('#btn-ajout-robot')
    attendre_toast(page, 'Enregistrer le point essai page', 'ok')
    expect(page.locator('#nom-point')).to_have_value('')
    ligne = page.locator('#liste-points li', has=page.locator('.nom', has_text='essai_page'))
    expect(ligne).to_have_count(1)

    ligne.locator('input[type=checkbox]').check()
    attendre_toast(page, 'Modifier la patrouille', 'ok')
    expect(page.locator('#ordre-patrouille')).to_contain_text('essai_page')
    ligne.locator('input[type=checkbox]').uncheck()
    attendre_toast(page, 'Modifier la patrouille', 'ok')
    expect(page.locator('#ordre-patrouille')).not_to_contain_text('essai_page')

    ligne.locator('button').click()
    confirmer(page, 'Supprimer')
    attendre_toast(page, 'Supprimer le point essai page', 'ok')
    expect(ligne).to_have_count(0)


def test_point_choisi_sur_la_carte_avec_sa_direction(page):
    """Appuyer à l'endroit, glisser vers le haut de la carte, relâcher : regard 90°."""
    base = page.evaluate("async () => (await import('/noyau/robot.js')).robot.points.base")
    x0, y0 = ecran(page, 'service-canvas', base['x'] + 0.5, base['y'])
    x1, y1 = ecran(page, 'service-canvas', base['x'] + 0.5, base['y'] + 1.0)
    page.mouse.move(x0, y0)
    page.mouse.down()
    page.mouse.move(x1, y1, steps=5)
    page.mouse.up()
    expect(page.locator('#service-info-selection')).to_contain_text('regard 90°')
    ouvrir_details(page, 'points')
    page.fill('#nom-point', 'lit')
    page.click('#btn-ajout-clic')
    attendre_toast(page, 'Enregistrer le point lit', 'ok')
    theta = page.evaluate("async () => (await import('/noyau/robot.js')).robot.points.lit.theta")
    assert abs(theta - 1.57) < 0.02
    ligne = page.locator('#liste-points li', has=page.locator('.nom', has_text='lit'))
    ligne.locator('button').click()
    confirmer(page, 'Supprimer')
    attendre_toast(page, 'Supprimer le point lit', 'ok')


def test_marge_de_securite(page):
    ouvrir_details(page, 'réglages')
    page.evaluate("""() => {
      const c = document.getElementById('curseur-marge');
      c.value = '0.3'; c.dispatchEvent(new Event('input'));
    }""")
    page.click('#btn-marge')
    attendre_toast(page, 'Marge de sécurité 0,30 m', 'ok')
    assert abs(rf.MARGE['valeur'] - 0.30) < 1e-6


def test_redemarrer_la_navigation(page):
    ouvrir_details(page, 'réglages')
    page.click('#btn-redemarrer')
    attendre_toast(page, 'Redémarrer la navigation', 'ok', timeout=10000)


def test_tete_depuis_service(page, factice):
    page.click('#btn-camera')
    expect(page.locator('#camera-contenu')).to_be_visible()
    depart = list(factice.esp32.position)
    tenir(page, 'l')
    assert factice.esp32.position[0] != pytest.approx(depart[0], abs=2), 'la tête n\'a pas tourné'
    expect(page.locator('#service-tete-lacet')).to_contain_text('droite')
    page.keyboard.press('r')
    attendre_toast(page, 'Recentrer la tête', 'ok', 'droit devant')


def test_camera_coupee_en_veille_rendue_au_reveil(page, factice):
    placer(page)
    page.click('#btn-camera')
    expect(page.locator('#service-en-direct')).to_have_text('EN DIRECT', timeout=LONG)
    factice.bus.publier('/argos/commande', rf.Msg(data='veille'))
    expect(page.locator('#service-message-video')).to_contain_text('EN VEILLE', timeout=LONG)
    expect(page.locator('#service-video')).not_to_have_attribute('src', re.compile('.'))
    factice.bus.publier('/argos/commande', rf.Msg(data='repos'))    # réveil
    expect(page.locator('#service-en-direct')).to_have_text('EN DIRECT', timeout=LONG)


def test_manuel_tete_conduite_et_stop(page, factice):
    prendre_les_commandes(page)
    # Tête : I = regarder vers le haut.
    depart = list(factice.esp32.position)
    tenir(page, 'i')
    assert factice.esp32.position[1] != pytest.approx(depart[1], abs=2), 'la tête n\'a pas bougé'
    expect(page.locator('#tete-tangage')).to_contain_text('haut')
    # Corps : W = avancer ; les ordres arrivent au robot (cmd_vel).
    vitesses = factice.bus.espionner('/cmd_vel')
    avant = len(vitesses)
    tenir(page, 'w', 0.5)
    assert any(v['linear']['x'] > 0 for v in vitesses[avant:]), 'aucun ordre d\'avancer'
    # Espace = STOP : ordres « vitesse 0 » répétés (un ordre d'avancer encore en
    # route peut arriver juste avant ; seuls les derniers comptent).
    page.keyboard.press('Space')
    time.sleep(0.6)
    assert len(vitesses) >= 3 and all(v['linear']['x'] == 0 for v in vitesses[-3:])
    assert factice.corps.v == 0
    page.click('#btn-recentrer')
    attendre_toast(page, 'Recentrer la tête', 'ok')
    page.click('#btn-aligner')
    t = toast(page, 'Aligner le corps sur la tête')
    expect(t).not_to_have_attribute('data-statut', 'en-cours', timeout=10000)


def test_manuel_avec_lidar_puis_libre(page):
    """Bouton « SANS LIDAR » : conduite avec freinage LiDAR, puis retour à la conduite libre."""
    prendre_les_commandes(page)
    bouton = page.locator('#btn-mode-lidar')
    expect(bouton).to_contain_text('SANS LIDAR')
    bouton.click()
    attendre_toast(page, 'Conduite avec LiDAR', 'ok')
    expect(bouton).to_contain_text('AVEC LIDAR')
    bouton.click()
    attendre_toast(page, 'Conduite libre', 'ok')
    expect(bouton).to_contain_text('SANS LIDAR')


def test_tete_muette_signalee(page, factice):
    prendre_les_commandes(page)
    factice.esp32.muet = True
    expect(temoin(page, 'Tête')).to_have_attribute('data-niveau', 'panne', timeout=LONG)
    tenir(page, 'i', 0.3)
    attendre_toast(page, 'Tête', 'erreur', 'ESP32')
    page.click('#btn-recentrer')
    attendre_toast(page, 'Recentrer la tête', 'erreur')
    factice.esp32.muet = False
    expect(temoin(page, 'Tête')).to_have_attribute('data-niveau', 'ok', timeout=LONG)


def test_repartiteur_muet_puis_reponse_tardive(page, factice):
    factice.repartiteur_suspendu.set()
    expect(page.locator('body')).to_have_class(re.compile('robot-muet'), timeout=6000)
    expect(page.locator('#bandeau-liaison')).to_be_visible()
    expect(page.locator('#bandeau-liaison')).to_contain_text('ne répond pas')
    menu_veille(page)
    attendre_toast(page, 'Veille', 'erreur', 'ne répond pas', timeout=6000)
    # Le robot repart : la commande attendait dans la file, le toast se met à jour.
    factice.repartiteur_suspendu.clear()
    attendre_toast(page, 'Veille', 'ok', timeout=8000)
    expect(page.locator('#bandeau-liaison')).to_be_hidden(timeout=5000)


def test_liaison_coupee_resultat_inconnu_puis_reconnexion(page, factice):
    # Une commande attend sa réponse quand la liaison tombe. Le répartiteur doit
    # être vraiment arrêté (robot muet), sinon il traite la commande avant la coupure.
    factice.repartiteur_suspendu.set()
    expect(page.locator('body')).to_have_class(re.compile('robot-muet'), timeout=6000)
    menu_veille(page)
    expect(toast(page, 'Veille')).to_be_visible()
    factice.rosbridge.couper_clients()
    attendre_toast(page, 'Veille', 'erreur', 'résultat inconnu', timeout=5000)
    expect(temoin(page, 'Liaison')).to_have_attribute('data-niveau', 'panne')
    factice.repartiteur_suspendu.clear()
    # Reconnexion seule (essai toutes les 3 s), puis état retrouvé.
    attendre_robot(page)
    # « veille » traitée à la reprise : VEILLE si le robot est placé, sinon REPOS.
    expect(page.locator('#etiquette-etat')).to_have_text(re.compile('^(VEILLE|REPOS)$'))
    expect(page.locator('#bandeau-liaison')).to_be_hidden()


def test_recue_puis_robot_muet_ne_reste_pas_en_cours(page, factice):
    # Le robot accuse réception puis se tait (répartiteur planté) : le toast ne
    # doit pas rester « en cours » pour toujours.
    factice.corps.amcl_repond = False            # « placer » attend AMCL : réponse reportée
    page.click('#btn-placer')
    x0, y0 = ecran(page, 'service-canvas', 9.0, -10.0)
    page.mouse.move(x0, y0)
    page.mouse.down()
    page.mouse.move(x0 + 30, y0, steps=3)
    page.mouse.up()
    expect(toast(page, 'Placer le robot')).to_contain_text('Reçue')
    factice.repartiteur_suspendu.set()
    attendre_toast(page, 'Placer le robot', 'erreur', 'ne répond plus', timeout=8000)
    factice.repartiteur_suspendu.clear()
    attendre_robot(page)
    # AMCL toujours muet : le robot finit par répondre « erreur » ; le toast le dit.
    attendre_toast(page, 'Placer le robot', 'erreur', timeout=10000)
    factice.corps.amcl_repond = True
    placer(page)                                 # pour les tests suivants


def test_conduite_refusee_quand_le_robot_est_muet(page, factice):
    prendre_les_commandes(page)
    corps = factice.bus.espionner('/argos/manuel/corps')
    factice.repartiteur_suspendu.set()
    expect(page.locator('body')).to_have_class(re.compile('robot-muet'), timeout=6000)
    avant = len(corps)
    tenir(page, 'w', 0.5)
    assert all(m['linear']['x'] <= 0 for m in corps[avant:]), (
        "ordre d'avancer envoyé à un robot muet")
    factice.repartiteur_suspendu.clear()
    attendre_robot(page)
    tenir(page, 'w', 0.3)                         # le robot répond de nouveau : on peut rouler
    assert any(m['linear']['x'] > 0 for m in corps[avant:])
    page.keyboard.press('Space')


def test_page_cachee_coupe_les_flux_sans_doublon(page, factice):
    cacher = """(oui) => {
      Object.defineProperty(document, 'hidden', { value: oui, configurable: true });
      document.dispatchEvent(new Event('visibilitychange'));
    }"""

    def abonnes(topic):
        return factice.bus.compteurs_ponts.get(topic, 0)

    # Les pages des tests précédents finissent de se fermer.
    fin = time.monotonic() + 5
    while abonnes('/odom') != 1 and time.monotonic() < fin:
        time.sleep(0.1)
    assert abonnes('/odom') == 1 and abonnes('/argos/sante') == 1
    for _ in range(5):
        page.evaluate(cacher, True)
        time.sleep(0.3)
        assert abonnes('/odom') == 0 and abonnes('/argos/sante') == 0
        assert abonnes('/argos/reponse') == 1           # les réponses restent écoutées
        page.evaluate(cacher, False)
        time.sleep(0.3)
    assert abonnes('/odom') == 1 and abonnes('/argos/sante') == 1
    # Côté navigateur aussi, un seul écouteur (roslib les empilait sans le rappel).
    ecouteurs = page.evaluate("""async () => {
      const { liaison } = await import('/noyau/liaison.js');
      return liaison.topic('/odom').ros.listeners('message').length;
    }""")
    assert ecouteurs == 1
    attendre_robot(page)                                  # santé revenue, actualisation faite
    menu_veille(page)
    attendre_toast(page, 'Veille', 'ok')


# =============================================================================
# Suivi d'une personne (étape 7d) : regard factice, personne immobile 2,5 m devant
# =============================================================================

def cacher_page(page, oui):
    """Comme un écran éteint ou un onglet en arrière-plan."""
    page.evaluate("""(oui) => {
      Object.defineProperty(document, 'hidden', { value: oui, configurable: true });
      document.dispatchEvent(new Event('visibilitychange'));
    }""", oui)


def attendre_etat(factice, etat, delai=5.0):
    fin = time.monotonic() + delai
    while factice.repartiteur.etat_publie != etat and time.monotonic() < fin:
        time.sleep(0.1)
    assert factice.repartiteur.etat_publie == etat


def lancer_suivi(page, factice):
    """Suis-moi, puis « C'est moi » : la personne proposée (1) est suivie."""
    montrer(page, 'Suivi')
    page.click('#btn-suis-moi')
    attendre_toast(page, 'Suis-moi', 'ok')
    expect(page.locator('#etiquette-etat')).to_have_text('SUIVI')
    expect(page.locator('#btn-suivi-moi')).to_be_enabled(timeout=5000)
    page.click('#btn-suivi-moi')
    attendre_toast(page, 'Suivre la personne 1', 'ok')
    attendre_etat(factice, 'SUIVI')


def test_suivi_choisir_la_personne_puis_changer(page, factice):
    vitesses = factice.bus.espionner('/cmd_vel_nav')
    montrer(page, 'Suivi')
    page.click('#btn-suis-moi')
    attendre_toast(page, 'Suis-moi', 'ok')
    # Le choix : l'image, un cadre par personne, la plus proche proposée (cadre plein).
    cadres = page.locator('#suivi-cadres button')
    expect(cadres).to_have_count(2, timeout=5000)
    expect(page.locator('#suivi-titre')).to_have_text('Qui suivre ?')
    expect(cadres.filter(has_text='1')).to_have_attribute('aria-pressed', 'true')
    expect(cadres.filter(has_text='2')).to_have_attribute('aria-pressed', 'false')
    expect(page.locator('#suivi-video')).to_have_attribute('src', re.compile('/flux'))
    expect(page.locator('#btn-suivi-changer')).to_be_hidden()
    expect(page.locator('#btn-suivi-stop')).to_be_visible()
    time.sleep(1.5)
    assert factice.repartiteur.etat_publie == 'SUIVI choix'
    assert all(v['linear']['x'] == 0 for v in vitesses), 'roulé avant le choix'
    # La personne 2 (à gauche) est choisie : il la suit, l'image est coupée.
    x0, y0, t0 = factice.corps.x, factice.corps.y, factice.corps.t
    page.click('#suivi-cadres button[data-numero="2"]')
    attendre_toast(page, 'Suivre la personne 2', 'ok')
    attendre_etat(factice, 'SUIVI')
    expect(page.locator('#suivi-titre')).to_have_text('Il vous suit', timeout=5000)
    expect(page.locator('#suivi-choix')).to_be_hidden()
    expect(page.locator('#suivi-video')).not_to_have_attribute('src', re.compile('.'))
    time.sleep(2.0)
    dx, dy = factice.corps.x - x0, factice.corps.y - y0
    gauche = -dx * math.sin(t0) + dy * math.cos(t0)
    assert gauche > 0.05, f'pas parti vers la personne 2 (à gauche : {gauche:.2f} m)'
    # Changer de personne : il s'arrête et redemande.
    page.click('#btn-suivi-changer')
    attendre_toast(page, 'Suis-moi', 'ok')
    attendre_etat(factice, 'SUIVI choix')
    expect(cadres).to_have_count(2, timeout=5000)
    time.sleep(0.5)
    assert factice.corps.v == 0
    page.click('#btn-suivi-stop')
    attendre_toast(page, 'Repos', 'ok')
    attendre_etat(factice, 'REPOS')
    expect(page.locator('#suivi-cadres button')).to_have_count(0)


def test_suivi_suis_moi_puis_stop(page, factice):
    vitesses = factice.bus.espionner('/cmd_vel_nav')
    lancer_suivi(page, factice)
    expect(page.locator('#suivi-titre')).to_have_text('Il vous suit', timeout=5000)
    expect(page.locator('#suivi-distance')).to_contain_text(' m')
    time.sleep(1.5)
    assert any(v['linear']['x'] > 0 for v in vitesses), 'le robot n\'a pas roulé'
    page.keyboard.press('Space')                      # STOP
    attendre_toast(page, 'Repos', 'ok')
    expect(page.locator('#etiquette-etat')).to_have_text('REPOS')
    time.sleep(0.5)
    assert vitesses[-1]['linear']['x'] == 0 and vitesses[-1]['angular']['z'] == 0
    assert factice.corps.v == 0
    expect(page.locator('#btn-suis-moi')).to_be_visible()


def test_suivi_continue_page_cachee_puis_s_arrete_seul(page, factice):
    # Le robot est autonome : écran éteint, il suit toujours ; il s'arrête de lui-même
    # quand il ne peut plus voir la personne (ici, regard muet).
    lancer_suivi(page, factice)
    cacher_page(page, True)                           # écran éteint
    time.sleep(4.0)
    assert factice.repartiteur.etat_publie == 'SUIVI'
    factice.regard.mode = 'muet'
    attendre_etat(factice, 'REPOS', delai=5.0)
    time.sleep(0.3)
    assert factice.corps.v == 0
    cacher_page(page, False)
    expect(page.locator('#journal')).to_contain_text('le regard ne répond plus')


def test_suivi_regard_en_panne(page, factice):
    lancer_suivi(page, factice)
    factice.regard.mode = 'panne'
    attendre_etat(factice, 'REPOS')
    expect(page.locator('#journal')).to_contain_text('regard en panne')


def test_suivi_tete_pas_commandee_depuis_service(page, factice):
    lancer_suivi(page, factice)
    montrer(page, 'Service')
    page.click('#btn-camera')
    expect(page.locator('#service-aide-tete')).to_be_visible()
    expect(page.locator('#btn-service-recentrer')).to_be_disabled()
    depart = list(factice.esp32.position)
    tenir(page, 'l')
    assert factice.esp32.position[0] == pytest.approx(depart[0], abs=1), 'la tête a tourné'
    assert factice.repartiteur.etat_publie == 'SUIVI'
    factice.bus.publier('/argos/commande', rf.Msg(data='repos'))
    expect(page.locator('#service-aide-tete')).to_be_hidden()


def test_obstacles_de_nav2_seulement_carte_a_l_ecran(page, factice):
    def abonnes():
        return factice.bus.compteurs_ponts.get('/global_costmap/costmap', 0)

    def attendre_abonnes(n):
        fin = time.monotonic() + 5
        while abonnes() != n and time.monotonic() < fin:
            time.sleep(0.1)
        assert abonnes() == n

    attendre_robot(page)
    montrer(page, 'service')
    attendre_abonnes(1)
    # Nav2 a vu un obstacle là où la carte est libre : la page le reçoit et le garde.
    grille = rf.lire_grille(os.path.join(rf.DOSSIER_CARTES, 'maison.yaml'))
    libre = grille['data'].index(0)
    grille['data'] = [100 if k == libre else v for k, v in enumerate(grille['data'])]
    factice.bus.publier('/global_costmap/costmap', rf.depuis_dict(grille))
    page.wait_for_function("""async () => {
      const { robot } = await import('/noyau/robot.js');
      return robot.obstacles !== null && robot.obstacles.data.includes(100);
    }""", timeout=LONG)
    # Carte plus à l'écran (Manuel) : plus rien demandé au robot.
    montrer(page, 'manuel')
    attendre_abonnes(0)
    montrer(page, 'service')
    attendre_abonnes(1)


def test_rechargement_retrouve_l_etat(page, factice):
    ramener_a_la_base(page, factice)
    page.locator('#points-appel button', has_text='salon').click()
    attendre_toast(page, 'Aller à salon', 'ok')
    page.reload()
    attendre_robot(page)
    expect(page.locator('#etiquette-etat')).to_have_text('APPEL')
    expect(page.locator('#points-appel button', has_text='couloir')).to_be_visible()
    expect(page.locator('#service-message-carte')).to_be_hidden()   # carte reçue


def test_commande_sans_liaison_dite(page, factice):
    factice.rosbridge.bloque = True        # la page croit être reliée, rien ne passe
    menu_veille(page)
    attendre_toast(page, 'Veille', 'erreur', 'ne répond pas', timeout=6000)
    factice.rosbridge.bloque = False


def test_changer_de_carte(page):
    page.select_option('#choix-carte', 'atelier')
    page.click('#btn-charger-carte')
    confirmer(page, 'Charger')
    attendre_toast(page, 'Charger la carte atelier', 'ok', timeout=15000)
    expect(page.locator('#service-titre-carte')).to_contain_text('atelier')
    expect(temoin(page, 'Placé')).to_have_attribute('data-niveau', 'attention', timeout=5000)
    # Retour à la carte de départ, pour les tests suivants.
    page.select_option('#choix-carte', 'maison')
    page.click('#btn-charger-carte')
    confirmer(page, 'Charger')
    attendre_toast(page, 'Charger la carte maison', 'ok', timeout=15000)


def test_cartographie_complete(page, factice):
    montrer(page, 'cartographie')
    page.click('#btn-cartographier')
    confirmer(page, 'Commencer')
    attendre_toast(page, 'Commencer une nouvelle carte', 'ok', timeout=10000)
    expect(page.locator('#etiquette-etat')).to_have_text('CARTOGRAPHIE')
    # Promener le robot : W part sur /cmd_vel_nav (lisseur puis collision_monitor).
    vitesses = factice.bus.espionner('/cmd_vel_nav')
    avant = len(vitesses)
    tenir(page, 'w', 0.4)
    assert any(v['linear']['x'] > 0 for v in vitesses[avant:])
    # Un nom déjà pris est refusé avant l'envoi.
    page.fill('#nom-carte', 'maison')
    expect(page.locator('#btn-enregistrer')).to_be_disabled()
    # Page rechargée pendant la cartographie : l'état revient, sans refus.
    page.reload()
    attendre_robot(page)
    expect(page.locator('#etiquette-etat')).to_have_text('CARTOGRAPHIE')
    expect(page.locator('#journal')).not_to_contain_text('Cartographie en cours : enregistrer')
    page.fill('#nom-carte', 'essai_page')
    page.click('#btn-enregistrer')
    attendre_toast(page, 'Enregistrer la carte essai page', 'ok', timeout=15000)
    expect(page.locator('#etiquette-etat')).not_to_have_text('CARTOGRAPHIE')


def test_completer_la_carte_actuelle(page, factice):
    nom = page.evaluate("async () => (await import('/noyau/robot.js')).robot.carteNom")
    # Carte enregistrée avec sa mémoire de SLAM (sinon le robot refuse de la compléter).
    for extension in ('.posegraph', '.data'):
        with open(os.path.join(rf.DOSSIER_CARTES, nom + extension), 'w') as fichier:
            fichier.write('factice')
    # Robot placé (déjà fait si le test précédent vient d'enregistrer une carte).
    if temoin(page, 'Placé').get_attribute('data-niveau') != 'ok':
        placer(page)
    montrer(page, 'cartographie')
    page.click('#btn-completer')
    confirmer(page, 'Compléter')
    attendre_toast(page, 'Compléter la carte', 'ok', timeout=10000)
    expect(page.locator('#etiquette-etat')).to_have_text('CARTOGRAPHIE')
    # Pas de nom à choisir : la carte garde le sien.
    expect(page.locator('#carto-titre-pendant')).to_have_text(f'Compléter {nom}')
    expect(page.locator('#nom-carte')).to_be_hidden()
    page.click('#btn-enregistrer-completee')
    confirmer(page, 'Enregistrer')
    attendre_toast(page, 'Enregistrer la carte complétée', 'ok', timeout=15000)
    expect(page.locator('#etiquette-etat')).not_to_have_text('CARTOGRAPHIE')
    assert os.path.isfile(os.path.join(rf.DOSSIER_CARTES, nom + '_avant.yaml'))
    expect(page.locator('#carto-completer')).to_be_visible()
