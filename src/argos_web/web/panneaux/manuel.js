// panneaux/manuel.js : rôle Manuel (conduire le corps et la tête, à vue).
// PC : croix de boutons et clavier (W A S D = corps, I J K L = tête, R = recentrer,
//      C = aligner le corps sur la tête, Espace = STOP).
// Touche tenue : le robot accélère peu à peu jusqu'au maximum (rampe de pont_moteurs).
// Écran tactile : deux joysticks.
// Les ordres ne partent que si le robot est en mode MANUEL et ce panneau visible.
// L'image de la caméra aussi : aucun flux sous le voile « Prendre les commandes ».

import { Croix } from "../outils/croix.js";
import { Joystick } from "../outils/joystick.js";
import { Flux } from "../outils/flux.js";
import { teteDuRobot, texteAngle } from "../outils/tete.js";

// ----- Liaison avec le robot --------------------------------------------------
const COMMANDE_ENTRER = "manuel";              // commande au répartiteur
const COMMANDE_ALIGNER = "aligner";            // le corps pivote vers le regard de la tête
const TOPIC_CORPS = "/argos/manuel/corps";     // geometry_msgs/Twist : avance m/s, rotation rad/s
// La tête (vitesse, recentrage, angles) passe par outils/tete.js.

// ----- Vitesses ---------------------------------------------------------------
const AVANCE_MAX = 0.70;                       // m/s (vitesse_max de base.yaml, mesurée)
const ROTATION_MAX = 2.0;                      // rad/s (environ 115 °/s)
const PERIODE_ENVOI = 100;                     // ms : ordres répétés tant qu'on tient
const DUREE_FREINAGE = 1500;                   // ms : STOP envoie « vitesse 0 » pendant ce temps
// Débattement de la tourelle autour de son centre (AMPLITUDE dans suivi_fluide.ino).
const LACET_MAX = 45, TANGAGE_MAX = 45;        // degrés

let robot, tete, flux, croixCorps, croixTete, joyCorps, joyTete;
let corps = { x: 0, y: 0 };
let minuterie = null, freinageJusqua = 0;
let topicCorps = null;
const $ = (id) => document.getElementById(id);
const virgule = (v, n) => v.toFixed(n).replace(".", ",");

function initialiser(r) {
  robot = r;
  tete = teteDuRobot(robot);
  flux = new Flux($("video"), afficherFlux);
  construireGraduations();

  const touchesCorps = { KeyW: "haut", KeyS: "bas", KeyA: "gauche", KeyD: "droite" };
  const touchesTete = { KeyI: "haut", KeyK: "bas", KeyJ: "gauche", KeyL: "droite" };
  croixCorps = new Croix($("croix-corps"), touchesCorps, (d) => { corps = d; ordres(); });
  croixTete = new Croix($("croix-tete"), touchesTete, piloterTete);
  joyCorps = new Joystick($("joystick-corps"), (d) => { corps = d; ordres(); });
  joyTete = new Joystick($("joystick-tete"), piloterTete);
  nommerTouches(touchesCorps, $("croix-corps"));
  nommerTouches(touchesTete, $("croix-tete"));

  $("btn-prendre").addEventListener("click", () => robot.envoyer(COMMANDE_ENTRER));
  $("btn-stop").addEventListener("click", stop);
  for (const id of ["btn-recentrer", "btn-recentrer-hud"]) {
    $(id).addEventListener("click", recentrer);
  }
  for (const id of ["btn-aligner", "btn-aligner-hud"]) {
    $(id).addEventListener("click", () => robot.envoyer(COMMANDE_ALIGNER));
  }
  $("btn-menu").addEventListener("click", () => document.dispatchEvent(new Event("ouvrir-menu")));

  robot.ecouter("connexion", () => {
    topicCorps = robot.topic(TOPIC_CORPS, "geometry_msgs/msg/Twist");
    topicCorps.advertise();
    majVoile();
  });
  robot.ecouter("deconnexion", () => { stop(); topicCorps = null; majVoile(); });
  robot.ecouter("etat", () => { if (!commandesPermises()) stop(); majVoile(); });
  robot.ecouter("vitesse", afficherVitesse);
  // Le cadre des règles suit l'image quand la fenêtre change de taille (ou de sens).
  new ResizeObserver(placerCadre).observe($("ecran"));

  // ----- Clavier -----
  document.addEventListener("keydown", (e) => {
    if (!clavierPermis()) return;
    if (e.repeat) { if (croixCorps.touches[e.code] || croixTete.touches[e.code] || e.code === "Space") e.preventDefault(); return; }
    if (e.code === "Space") { e.preventDefault(); stop(); return; }
    if (e.code === "KeyR") { recentrer(); return; }
    if (e.code === "KeyC") { robot.envoyer(COMMANDE_ALIGNER); return; }
    if (croixCorps.touche(e.code, true) || croixTete.touche(e.code, true)) e.preventDefault();
  });
  document.addEventListener("keyup", (e) => {
    croixCorps.touche(e.code, false);
    croixTete.touche(e.code, false);
  });
  window.addEventListener("blur", stop);   // fenêtre quittée : tout s'arrête
  // Onglet caché ou écran éteint : le robot s'arrête (sur téléphone, « blur » ne
  // vient pas toujours au verrouillage) et on coupe le flux : la caméra se ferme.
  document.addEventListener("visibilitychange", () => {
    if (robot.visible !== "manuel") return;
    if (document.hidden) stop();
    majVoile();
  });

  majVoile();
}

// ===== Permissions ===============================================================
function commandesPermises() {
  return robot.connecte && robot.etat.mode === "MANUEL" && robot.visible === "manuel";
}
function clavierPermis() {
  const saisie = ["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement.tagName);
  return commandesPermises() && !saisie;
}

// Voile posé sur l'image tant que le robot n'est pas en mode Manuel. Décide aussi
// du flux et des angles de la tête : seulement en MANUEL, panneau visible, onglet affiché.
function majVoile() {
  const enManuel = robot.connecte && robot.etat.mode === "MANUEL";
  const regarde = enManuel && robot.visible === "manuel" && !document.hidden;
  if (regarde) { flux.demarrer(); tete.suivreAngles(afficherTete); }
  else { flux.arreter(); if (robot.visible === "manuel") tete.suivreAngles(null); }
  $("voile-manuel").hidden = enManuel;
  $("btn-prendre").hidden = !robot.connecte;
  for (const id of ["btn-recentrer", "btn-aligner", "btn-recentrer-hud", "btn-aligner-hud"]) {
    $(id).disabled = !enManuel;
  }
  for (const c of [croixCorps, croixTete, joyCorps, joyTete]) c.actif = enManuel;
  if (enManuel) return;
  const mode = robot.etat.mode;
  if (!robot.connecte) {
    $("voile-titre").textContent = "Robot hors ligne";
    $("voile-texte").textContent = "La page se reconnecte toute seule dès que le robot répond.";
  } else if (!mode || mode === "VEILLE") {
    $("voile-titre").textContent = "Conduire le robot à la main";
    $("voile-texte").textContent = "Le robot est au repos. Une fois les commandes prises, la caméra "
      + "s'allume et le robot obéit à vos touches. « Veille » les lui rend.";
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
  if (!commandesPermises() || !topicCorps) return;
  // Joystick : proportionnel. Touche tenue : le maximum est demandé, et c'est la
  // rampe du robot (pont_moteurs) qui fait monter la vitesse peu à peu.
  const avance = corps.y * AVANCE_MAX;
  const rotation = -corps.x * ROTATION_MAX;
  // Un ordre pour le corps seulement si une direction est tenue, ou pendant un freinage.
  if (avance || rotation || Date.now() < freinageJusqua) {
    topicCorps.publish({ linear: { x: avance, y: 0, z: 0 }, angular: { x: 0, y: 0, z: rotation } });
  }
  if (!enCours() && minuterie) { clearInterval(minuterie); minuterie = null; }
}

function stop() {
  croixCorps.toutRelacher();
  croixTete.toutRelacher();
  if (joyCorps.doigt !== null) joyCorps.relacher();
  if (joyTete.doigt !== null) joyTete.relacher();
  corps = { x: 0, y: 0 };
  // La tête est aussi commandée depuis Service : on ne l'arrête que d'ici.
  if (robot.visible === "manuel") tete.arreter();
  // Freinage : « vitesse 0 » répété un moment, sinon le robot passerait en roue libre.
  freinageJusqua = Date.now() + DUREE_FREINAGE;
  ordres();
}

// Tête : seulement en MANUEL, panneau visible (outils/tete.js répète l'ordre).
// Un relâchement passe toujours, pour que la tête s'arrête.
function piloterTete(direction) {
  if (commandesPermises() || !(direction.x || direction.y)) tete.piloter(direction);
}
function recentrer() {
  if (commandesPermises() && tete.recentrer()) robot.journal("→ Tête : retour au centre");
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
  cacher() { stop(); flux.arreter(); tete.suivreAngles(null); },
};
