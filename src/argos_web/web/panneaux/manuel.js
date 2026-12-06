// panneaux/manuel.js : rôle Manuel (conduire le corps et la tête, à vue).
// PC : croix de boutons et clavier (W A S D = corps, I J K L = tête, R = recentrer,
//      C = aligner le corps sur la tête, Espace = STOP).
// Touche tenue : le robot accélère peu à peu jusqu'au maximum (rampe de pont_moteurs).
// Écran tactile : deux joysticks.
// Les ordres ne partent que si le robot est en mode MANUEL et ce panneau visible.
// L'image de la caméra aussi : aucun flux sous le voile « Prendre les commandes ».
// Bouton en haut à droite de l'image : conduite libre (à vue, comme avant) ou avec
// LiDAR (collision_monitor de Nav2 ralentit puis arrête le robot devant un obstacle).

import { Croix } from "../outils/croix.js";
import { Joystick } from "../outils/joystick.js";
import { Flux } from "../outils/flux.js";
import { teteDuRobot, PiloteTete, texteAngle } from "../outils/tete.js";
import { liaison } from "../noyau/liaison.js";
import { brancher } from "../noyau/commandes.js";
import { clavier } from "../ui/clavier.js";

// ----- Liaison avec le robot --------------------------------------------------
const COMMANDE_ENTRER = "manuel";              // commande au répartiteur
const COMMANDE_ALIGNER = "aligner";            // le corps pivote vers le regard de la tête
// Façon de conduire : « manuel lidar » ou « manuel libre » ; état « MANUEL lidar » ou « MANUEL ».
const TOPIC_CORPS = "/argos/manuel/corps";     // geometry_msgs/Twist : avance m/s, rotation rad/s
// La tête (vitesse, recentrage, angles) passe par outils/tete.js.
// Toutes les commandes au répartiteur passent par noyau/commandes.js (toast de suivi).

// ----- Vitesses ---------------------------------------------------------------
const AVANCE_MAX = 0.70;                       // m/s (vitesse_max de base.yaml, mesurée)
const ROTATION_MAX = 2.0;                      // rad/s (environ 115 °/s)
const PERIODE_ENVOI = 100;                     // ms : ordres répétés tant qu'on tient
const DUREE_FREINAGE = 1500;                   // ms : STOP envoie « vitesse 0 » pendant ce temps
// Débattement de la tourelle autour de son centre (AMPLITUDE dans suivi_fluide.ino).
const LACET_MAX = 45, TANGAGE_MAX = 45;        // degrés

const TOUCHES_CORPS = { KeyW: "haut", KeyS: "bas", KeyA: "gauche", KeyD: "droite" };

let robot, flux, croixCorps, joyCorps, piloteTete;
let corps = { x: 0, y: 0 };
let minuterie = null, freinageJusqua = 0;
let topicCorps = null;
const $ = (id) => document.getElementById(id);
const virgule = (v, n) => v.toFixed(n).replace(".", ",");

function initialiser(r) {
  robot = r;
  flux = new Flux($("video"), afficherFlux);
  topicCorps = liaison.topic(TOPIC_CORPS, "geometry_msgs/msg/Twist");
  topicCorps.annoncer();
  construireGraduations();

  croixCorps = new Croix($("croix-corps"), TOUCHES_CORPS, (d) => { corps = d; ordres(); });
  joyCorps = new Joystick($("joystick-corps"), (d) => { corps = d; ordres(); });
  piloteTete = new PiloteTete({
    elementCroix: $("croix-tete"),
    elementJoystick: $("joystick-tete"),
    permis: commandesPermises,
  });
  nommerTouches(TOUCHES_CORPS, $("croix-corps"));
  nommerTouches(piloteTete.croix.touches, $("croix-tete"));

  brancher($("btn-prendre"), () => COMMANDE_ENTRER);
  brancher($("btn-mode-lidar"), () => `${COMMANDE_ENTRER} ${avecLidar() ? "libre" : "lidar"}`);
  $("btn-stop").addEventListener("click", stop);
  for (const id of ["btn-recentrer", "btn-recentrer-hud"]) {
    $(id).addEventListener("click", recentrer);
  }
  for (const id of ["btn-aligner", "btn-aligner-hud"]) {
    brancher($(id), () => commandesPermises() && COMMANDE_ALIGNER);
  }
  $("btn-menu").addEventListener("click", () => document.dispatchEvent(new Event("ouvrir-menu")));

  robot.ecouter("connexion", majVoile);
  robot.ecouter("deconnexion", () => { stop(); majVoile(); });
  robot.ecouter("etat", () => { if (!commandesPermises()) stop(); majVoile(); majModeLidar(); });
  robot.ecouter("sante", majModeLidar);
  // Robot muet (Wi-Fi qui décroche sans couper la liaison...) : on freine et on
  // n'accepte plus d'ordre de mouvement jusqu'à son retour.
  robot.ecouter("vivant", (vivant) => { if (!vivant && robot.visible === "manuel") stop(); });
  robot.ecouter("vitesse", afficherVitesse);
  // Le cadre des règles suit l'image quand la fenêtre change de taille (ou de sens).
  new ResizeObserver(placerCadre).observe($("ecran"));

  // ----- Clavier (ui/clavier.js) : reçu seulement quand ce panneau est visible -----
  clavier.enregistrer("manuel", {
    appuyer(code) {
      if (code === "Space" && enManuelVisible()) { stop(); return true; }   // STOP passe toujours
      if (!commandesPermises()) return false;
      if (code === "KeyR") { recentrer(); return true; }
      if (code === "KeyC") { $("btn-aligner").click(); return true; }
      return croixCorps.touche(code, true) || piloteTete.touche(code, true);
    },
    prend: (code) => (code === "Space" && enManuelVisible())
      || (commandesPermises() && (Boolean(TOUCHES_CORPS[code]) || piloteTete.prend(code))),
    relacher(code) { croixCorps.touche(code, false); piloteTete.touche(code, false); },
    // Fenêtre quittée ou onglet caché : tout s'arrête (sur téléphone, « blur » ne
    // vient pas toujours au verrouillage).
    toutRelacher: () => { if (robot.visible === "manuel") stop(); },
  });
  // Onglet caché ou écran éteint : on coupe aussi le flux, la caméra se ferme.
  document.addEventListener("visibilitychange", () => { if (robot.visible === "manuel") majVoile(); });

  majVoile();
  majModeLidar();
}

// ===== Conduite libre ou avec LiDAR ===============================================
function avecLidar() { return robot.etat.mode === "MANUEL" && robot.etat.cible === "lidar"; }
function majModeLidar() {
  const bouton = $("btn-mode-lidar"), lidar = avecLidar();
  // Avec LiDAR, les ordres passent par Nav2 : s'il n'est pas actif, rien ne passe.
  const bloque = lidar && robot.sante && robot.sante.navigation !== "active";
  bouton.classList.toggle("avec-lidar", lidar && !bloque);
  bouton.replaceChildren(lidar ? "AVEC LIDAR" : "SANS LIDAR");
  const suite = document.createElement("span");
  suite.className = "long";
  suite.textContent = !lidar ? " · CONDUITE À VUE"
    : bloque ? " · NAVIGATION ARRÊTÉE, LE ROBOT NE BOUGE PAS" : " · FREINE DEVANT LES OBSTACLES";
  bouton.append(suite);
  bouton.title = lidar ? "Appuyer pour conduire sans LiDAR (libre, à vue)"
    : "Appuyer pour conduire avec le LiDAR (ralentit puis s'arrête devant un obstacle)";
}

// ===== Permissions ===============================================================
// Mode Manuel, panneau visible : assez pour freiner (STOP passe toujours).
function enManuelVisible() {
  return robot.connecte && robot.etat.mode === "MANUEL" && robot.visible === "manuel";
}
// Pour faire bouger : en plus, le robot doit répondre (santé reçue récemment).
function commandesPermises() {
  return enManuelVisible() && robot.vivant === true;
}

// Voile posé sur l'image tant que le robot n'est pas en mode Manuel. Décide aussi
// du flux et des angles de la tête : seulement en MANUEL, panneau visible, onglet affiché.
function majVoile() {
  const enManuel = robot.connecte && robot.etat.mode === "MANUEL";
  const regarde = enManuel && robot.visible === "manuel" && !document.hidden;
  if (regarde) { flux.demarrer(); teteDuRobot().suivreAngles(afficherTete); }
  else { flux.arreter(); if (robot.visible === "manuel") teteDuRobot().suivreAngles(null); }
  $("voile-manuel").hidden = enManuel;
  $("btn-prendre").hidden = !robot.connecte;
  for (const id of ["btn-recentrer", "btn-aligner", "btn-recentrer-hud", "btn-aligner-hud"]) {
    $(id).disabled = !enManuel;
  }
  croixCorps.actif = joyCorps.actif = enManuel;
  piloteTete.actif = enManuel;
  if (enManuel) return;
  const mode = robot.etat.mode;
  if (!robot.connecte) {
    $("voile-titre").textContent = "Robot hors ligne";
    $("voile-texte").textContent = "La page se reconnecte toute seule dès que le robot répond.";
  } else if (!mode || mode === "REPOS" || mode === "VEILLE") {
    $("voile-titre").textContent = "Conduire le robot à la main";
    $("voile-texte").textContent = "Le robot est au repos. Une fois les commandes prises, la caméra "
      + "s'allume et le robot obéit à vos touches. Menu ⏻, « Veille », les lui rend.";
  } else {
    $("voile-titre").textContent = "Conduire le robot à la main";
    $("voile-texte").textContent = `Le robot est occupé (${mode}). Prendre les commandes arrête cette tâche.`;
  }
}

// ===== Envoi des ordres ==========================================================
// Appelée à chaque changement : envoie tout de suite, puis répète tant qu'on tient.
// Corps, comme une voiture : touche lâchée = plus aucun ordre, le robot passe en
// roue libre (pont_moteurs) ; STOP ou sens opposé = ordre explicite, le robot freine.
function ordres() {
  envoyer();
  if (enCours() && !minuterie) minuterie = setInterval(envoyer, PERIODE_ENVOI);
}
function enCours() {
  return corps.x || corps.y || Date.now() < freinageJusqua;
}

function envoyer() {
  if (!enManuelVisible()) {
    if (minuterie) { clearInterval(minuterie); minuterie = null; }
    return;
  }
  // Joystick : proportionnel. Touche tenue : le maximum est demandé, et c'est la
  // rampe du robot (pont_moteurs) qui fait monter la vitesse peu à peu.
  // Robot muet : seulement des « 0 » (freinage).
  const permis = commandesPermises();
  const avance = permis ? corps.y * AVANCE_MAX : 0;
  const rotation = permis ? -corps.x * ROTATION_MAX : 0;
  // Un ordre pour le corps seulement si une direction est tenue, ou pendant un freinage.
  if (avance || rotation || Date.now() < freinageJusqua) {
    topicCorps.publier({ linear: { x: avance, y: 0, z: 0 }, angular: { x: 0, y: 0, z: rotation } });
  }
  if (!enCours() && minuterie) { clearInterval(minuterie); minuterie = null; }
}

function stop() {
  croixCorps.toutRelacher();
  if (joyCorps.doigt !== null) joyCorps.relacher();
  corps = { x: 0, y: 0 };
  // La tête est aussi commandée depuis Service : on ne l'arrête que d'ici.
  if (robot.visible === "manuel") piloteTete.relacher();
  // Freinage : « vitesse 0 » répété un moment, sinon le robot passerait en roue libre.
  freinageJusqua = Date.now() + DUREE_FREINAGE;
  ordres();
}

// Tête : seulement en MANUEL, panneau visible (règle « permis » de PiloteTete).
// Recentrer vérifie que la tête revient bien au centre (toast).
function recentrer() {
  if (commandesPermises()) teteDuRobot().recentrer();
}

// ===== Instruments ===============================================================
function construireGraduations() {
  // Deux règles (gauche / droite et haut / bas) : 19 traits de -45° à +45°,
  // un tous les 5°, un grand tous les 15°.
  const traits = () => Array.from({ length: 19 }, (_, i) => {
    const trait = document.createElement("span");
    if (i % 3 === 0) trait.className = "grande";
    return trait;
  });
  $("graduations").replaceChildren(...traits());
  // Règle verticale : les traits passent avant le repère, qui reste en dernier.
  $("graduations-verticales").prepend(...traits());
}

// Angles de la tête par rapport au corps (degrés) : x = gauche (+), y = haut (+).
function afficherTete({ x: lacetTete, y: tangage }) {
  const borne = (v, max) => Math.max(-max, Math.min(max, v));
  const cote = texteAngle;
  // Règle : la gauche est à gauche (angle positif = curseur vers la gauche).
  $("curseur-tete").style.left = `${50 - (borne(lacetTete, LACET_MAX) / LACET_MAX) * 50}%`;
  $("texte-tete").textContent = cote(lacetTete, "G", "D");
  $("repere-inclinaison").style.top = `${50 - (borne(tangage, TANGAGE_MAX) / TANGAGE_MAX) * 50}%`;
  $("texte-inclinaison").textContent = cote(tangage, "H", "B");
  $("tete-lacet").textContent = cote(lacetTete, "gauche", "droite");
  $("tete-tangage").textContent = cote(tangage, "haut", "bas");
  // Vue de dessus : tourner à gauche = sens inverse des aiguilles d'une montre.
  $("fleche-tete").style.transform = `rotate(${-lacetTete}deg)`;
}

function afficherVitesse({ avance, rotation }) {
  const degres = (rotation * 180) / Math.PI;
  $("niveau-vitesse").style.height = `${Math.min(Math.abs(avance) / AVANCE_MAX, 1) * 100}%`;
  $("niveau-vitesse").classList.toggle("recul", avance < -0.005);
  $("jauge-vitesse").textContent = virgule(avance, 2);
  $("vitesse-stop").textContent = `${virgule(avance, 2)} m/s · ${Math.round(degres)} °/s`;
  $("roues-avance").textContent = `${virgule(avance, 2)} m/s`;
  $("roues-rotation").textContent = `${Math.round(degres)} °/s`;
}

// Place le cadre des règles exactement sur l'image affichée. L'image garde ses
// proportions (16:9 pour 1280 x 720, nœud camera) : sur un écran d'autres proportions,
// des bandes noires apparaissent, et les règles ne doivent pas y tomber.
function placerCadre() {
  const vue = $("ecran"), image = $("video"), cadre = $("cadre-image");
  const proportion = image.naturalWidth > 0 ? image.naturalWidth / image.naturalHeight : 16 / 9;
  const l = vue.clientWidth, h = vue.clientHeight;
  const largeur = Math.min(l, h * proportion), hauteur = largeur / proportion;
  cadre.style.width = `${largeur}px`;
  cadre.style.height = `${hauteur}px`;
  cadre.style.left = `${(l - largeur) / 2}px`;
  cadre.style.top = `${(h - hauteur) / 2}px`;
}

// Sur un clavier AZERTY, W A S D sont à la place de Z Q S D : on affiche la vraie
// lettre si le navigateur sait la donner (Chrome, Edge). Sinon, on garde W A S D.
async function nommerTouches(touches, croix) {
  if (!navigator.keyboard || !navigator.keyboard.getLayoutMap) return;
  try {
    const carte = await navigator.keyboard.getLayoutMap();
    for (const [code, sens] of Object.entries(touches)) {
      const lettre = carte.get(code);
      const bouton = croix.querySelector(`[data-sens=${sens}]`);
      if (lettre && bouton) bouton.textContent = lettre.toUpperCase();
    }
  } catch { /* refusé par le navigateur : on garde les lettres d'origine */ }
}

// ===== Image de la caméra ========================================================
// Messages sur l'image selon l'état du flux (outils/flux.js).
function afficherFlux(etat) {
  const message = $("message-video"), direct = $("en-direct");
  message.hidden = etat === "direct";
  message.textContent = etat === "erreur" ? "IMAGE INDISPONIBLE · NOUVEL ESSAI DANS 3 S"
    : etat === "attente" ? "ALLUMAGE DE LA CAMÉRA…" : "IMAGE DE LA CAMÉRA";
  direct.textContent = etat === "direct" ? "EN DIRECT" : "SANS IMAGE";
  direct.classList.toggle("coupe", etat !== "direct");
  if (etat === "direct") placerCadre();
}

export default {
  role: "manuel",
  titre: "Manuel",
  modes: ["MANUEL"],
  initialiser,
  montrer: majVoile,   // le flux ne démarre qu'en MANUEL (voir majVoile)
  cacher() { stop(); flux.arreter(); teteDuRobot().suivreAngles(null); },
};
