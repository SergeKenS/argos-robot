// panneaux/cartographie.js : rôle Cartographie (dessiner une nouvelle carte, ou
// compléter la carte actuelle).
// Commandes envoyées au répartiteur : cartographier, completer, enregistrer <nom>
// (nouvelle carte), enregistrer (carte complétée, écrasée), abandonner.
// État du robot : « CARTOGRAPHIE » (nouvelle) ou « CARTOGRAPHIE <carte> » (complétée).
// Pendant la cartographie, on promène le robot : les vitesses partent sur
// /cmd_vel_nav, là où Nav2 publie les siennes, pour passer par le lisseur de
// vitesse puis par collision_monitor (arrêt devant un obstacle vu par le LiDAR).

import { Carte } from "../outils/carte.js";
import { Croix } from "../outils/croix.js";
import { liaison } from "../noyau/liaison.js";
import { brancher } from "../noyau/commandes.js";
import { confirmer } from "../ui/dialogue.js";
import { clavier } from "../ui/clavier.js";

const FORMAT_NOM = /^[a-z0-9_]+$/;
// Vitesse = maximum du lisseur de vitesse de Nav2 (nav2_params.yaml), pour couvrir
// vite une grande surface. Rotation lente : au-delà de 0,5 rad/s, la carte se dédouble
// sur le vrai robot (mesuré).
const VITESSE_AVANCE = 0.5;    // m/s
const VITESSE_ROTATION = 0.5;  // rad/s
const PERIODE_ENVOI = 100;     // ms : on répète l'ordre tant qu'une touche est tenue
const TOUCHES = { KeyW: "haut", KeyS: "bas", KeyA: "gauche", KeyD: "droite",
  ArrowUp: "haut", ArrowDown: "bas", ArrowLeft: "gauche", ArrowRight: "droite" };

let robot, croix, topicVitesse, minuterie = null;
const $ = (id) => document.getElementById(id);

function initialiser(r) {
  robot = r;
  new Carte($("carto-canvas"), robot, { message: $("carto-message-carte"), avecPoints: false });
  croix = new Croix($("carto-croix"), TOUCHES, piloter);
  topicVitesse = liaison.topic("/cmd_vel_nav", "geometry_msgs/msg/Twist");
  topicVitesse.annoncer();

  robot.ecouter("etat", majEtat);
  robot.ecouter("deconnexion", arreter);
  robot.ecouter("vivant", (vivant) => { if (!vivant) arreter(); });   // robot muet : on lâche tout

  brancher($("btn-cartographier"), async () => (await confirmer({
    titre: "Commencer une nouvelle carte ?",
    texte: "Le robot s'arrête ; promenez-le ensuite. La base sera placée là où il se trouve maintenant.",
    bouton: "Commencer",
  })) && "cartographier");
  brancher($("btn-completer"), async () => (await confirmer({
    titre: `Compléter la carte ${robot.carteNom} ?`,
    texte: "Le robot doit être bien placé : sinon les nouvelles zones seront de travers. "
      + "Promenez-le ensuite dans les zones à ajouter.",
    bouton: "Compléter",
  })) && "completer");

  $("nom-carte").addEventListener("input", (e) => {
    e.target.value = e.target.value.toLowerCase().replace(/[\s-]/g, "_");
    majNom();
  });
  // Le nom n'est effacé que si la carte est bien enregistrée.
  brancher($("btn-enregistrer"), () => nomCarte() && `enregistrer ${nomCarte()}`, (reponse) => {
    if (reponse.statut === "ok") { $("nom-carte").value = ""; majNom(); }
  });
  brancher($("btn-enregistrer-completee"), async () => (await confirmer({
    titre: `Enregistrer la carte ${robot.etat.cible} ?`,
    texte: `Elle remplace l'ancienne, gardée sous « ${robot.etat.cible}_avant ». Les points restent.`,
    bouton: "Enregistrer",
  })) && "enregistrer");
  brancher($("btn-abandonner"), async () => (await confirmer({
    titre: completee() ? "Abandonner les ajouts ?" : "Abandonner la nouvelle carte ?",
    texte: completee() ? "La carte reste comme avant." : "Elle sera perdue.",
    bouton: "Abandonner", danger: true,
  })) && "abandonner");

  // Clavier (ui/clavier.js) : W A S D et flèches, seulement pendant la cartographie.
  clavier.enregistrer("cartographie", {
    appuyer: (code) => conduitePermise() && croix.touche(code, true),
    prend: (code) => conduitePermise() && Boolean(TOUCHES[code]),
    relacher: (code) => croix.touche(code, false),
    toutRelacher: arreter,
  });
  majEtat();
  majNom();
}

function enCartographie() { return robot.etat.mode === "CARTOGRAPHIE"; }
// Nom de la carte complétée, ou null pour une nouvelle carte.
function completee() { return enCartographie() ? robot.etat.cible : null; }
// Promener le robot : seulement s'il répond (santé reçue récemment).
function conduitePermise() { return enCartographie() && robot.vivant === true; }

// Un nom déjà pris écraserait une carte existante : refusé, et on dit pourquoi.
function nomCarte() {
  const nom = $("nom-carte").value;
  return FORMAT_NOM.test(nom) && !robot.cartes.includes(nom) ? nom : null;
}
function majNom() {
  const nom = $("nom-carte").value;
  const pris = robot.cartes.includes(nom), mauvais = nom !== "" && !FORMAT_NOM.test(nom);
  $("btn-enregistrer").disabled = !nomCarte();
  $("aide-nom-carte").textContent = pris ? `La carte « ${nom} » existe déjà : choisissez un autre nom.`
    : mauvais ? "Minuscules, chiffres et « _ » seulement."
    : "Quand tout est dessiné : un nom (minuscules, chiffres, « _ »), puis Enregistrer.";
  $("aide-nom-carte").classList.toggle("erreur", pris || mauvais);
}

function majEtat() {
  const actif = enCartographie();
  $("carto-avant").hidden = actif;
  $("carto-completer").hidden = actif;
  $("carto-pendant").hidden = !actif;
  // Carte complétée : pas de nom à choisir, elle garde le sien.
  const nom = completee();
  for (const e of document.querySelectorAll("#carto-pendant [data-nouvelle-seulement]")) e.hidden = Boolean(nom);
  $("btn-enregistrer").hidden = Boolean(nom);
  $("btn-enregistrer-completee").hidden = !nom;
  $("carto-titre-pendant").textContent = nom ? `Compléter ${nom}` : "Promener le robot";
  croix.actif = actif;
  if (!actif) arreter();
}

// Direction de la croix : y = avancer (+) ou reculer (-), x = droite (+) ou gauche (-).
function piloter({ x, y }) {
  clearInterval(minuterie);
  minuterie = null;
  if ((x || y) && !conduitePermise()) { publier(0, 0); return; }
  const avance = y * VITESSE_AVANCE, rotation = -x * VITESSE_ROTATION;
  publier(avance, rotation);
  // Tant qu'on tient, on répète. Si la page se fige ou perd le réseau, les envois
  // cessent et le lisseur de vitesse de Nav2 arrête le robot seul au bout de 1 s.
  if (avance !== 0 || rotation !== 0) minuterie = setInterval(() => publier(avance, rotation), PERIODE_ENVOI);
}

function publier(avance, rotation) {
  topicVitesse.publier({ linear: { x: avance, y: 0, z: 0 }, angular: { x: 0, y: 0, z: rotation } });
}

function arreter() {
  croix.toutRelacher();
  clearInterval(minuterie);
  minuterie = null;
}

export default {
  role: "cartographie",
  titre: "Cartographie",
  modes: ["CARTOGRAPHIE"],
  initialiser,
  cacher: arreter,
};
