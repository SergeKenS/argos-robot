// noyau/robot.js : ce que la page sait du robot, partagé par tous les panneaux.
// Rempli par les messages du robot ; chaque changement est annoncé par un
// événement (robot.ecouter) : connexion, deconnexion, etat, points, carte, pose,
// vitesse, sante, vivant, journal, obstacles.
// Les panneaux ne parlent jamais à ROS : ils lisent ici et commandent par
// noyau/commandes.js.

import { liaison } from "./liaison.js";
import { etatEnClair } from "./textes.js";

// Sans message de santé depuis ce temps (ms), le répartiteur est déclaré muet :
// il en publie un par seconde tant que la page écoute.
const SILENCE_MAX = 3500;
const JOURNAL_MAX = 200;

const T = {
  chaine: "std_msgs/msg/String",
  pose: "geometry_msgs/msg/PoseWithCovarianceStamped",
  carte: "nav_msgs/msg/OccupancyGrid",
  odom: "nav_msgs/msg/Odometry",
};

// ===== Petits calculs sur les poses 2D {x, y, t} =================================
export function lacet(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
function composer(a, b) {
  const c = Math.cos(a.t), s = Math.sin(a.t);
  return { x: a.x + c * b.x - s * b.y, y: a.y + s * b.x + c * b.y, t: a.t + b.t };
}
function inverser(p) {
  const c = Math.cos(p.t), s = Math.sin(p.t);
  return { x: -(c * p.x + s * p.y), y: -(-s * p.x + c * p.y), t: -p.t };
}

export const robot = {
  etat: { mode: null, cible: null, texte: "" },   // dernier /argos/etat
  points: {},                 // { nom: {x, y, theta} }
  patrouille: [],             // [nom, ...]
  carteNom: null,             // carte chargée
  cartes: [],                 // cartes disponibles
  carte: null,                // dernier message de carte (OccupancyGrid)
  obstacles: null,            // carte de Nav2 (obstacles vus en plus de la carte), si regardée
  pose: null,                 // position sur la carte {x, y, t}
  vitesse: null,              // {avance m/s, rotation rad/s} d'après /odom
  sante: null,                // dernier /argos/sante (voir repartiteur.py)
  // Le répartiteur parle : true (santé reçue il y a moins de 3,5 s), false (muet),
  // null (pas encore de nouvelles depuis la connexion, ou hors ligne).
  vivant: null,
  visible: null,              // rôle du panneau affiché
  journal: [],                // du plus récent au plus ancien : {heure, texte, niveau}

  get connecte() { return liaison.connecte; },

  ecouteurs: {},
  ecouter(evenement, fonction) { (this.ecouteurs[evenement] ||= []).push(fonction); },
  emettre(evenement, ...valeurs) {
    for (const fonction of this.ecouteurs[evenement] || []) {
      try { fonction(...valeurs); } catch (erreur) { console.error(erreur); }
    }
  },

  // Obstacles vus par le LiDAR et gardés en mémoire par Nav2 (carte globale) :
  // reçus seulement tant qu'une carte qui les montre est à l'écran (oui = true),
  // et au plus une fois toutes les 2 s. Personne ne regarde : Nav2 ne les envoie pas.
  suivreObstacles(oui) {
    spectateursObstacles += oui ? 1 : -1;
    if (spectateursObstacles > 0 && !arreterObstacles) {
      arreterObstacles = topicObstacles().ecouter((m) => { robot.obstacles = m; robot.emettre("obstacles"); });
    } else if (spectateursObstacles <= 0 && arreterObstacles) {
      arreterObstacles();
      arreterObstacles = null;
      robot.obstacles = null;
    }
  },

  // Ajoute une ligne au journal de la page (historique).
  noter(texte, niveau = "info") {
    const d = new Date(), deux = (n) => String(n).padStart(2, "0");
    const heure = `${deux(d.getHours())}:${deux(d.getMinutes())}:${deux(d.getSeconds())}`;
    this.journal.unshift({ heure, texte, niveau });
    if (this.journal.length > JOURNAL_MAX) this.journal.length = JOURNAL_MAX;
    this.emettre("journal");
  },
};

let carteVersOdom = null;     // écart carte → odométrie (voir recevoirPoseCarte)
let spectateursObstacles = 0, arreterObstacles = null;
const PERIODE_OBSTACLES = 2000;   // ms entre deux envois de la carte de Nav2
function topicObstacles() {
  return liaison.topic("/global_costmap/costmap", T.carte,
    { throttle_rate: PERIODE_OBSTACLES, queue_length: 1 });
}
let odomActuelle = null;
let minuterieSilence = null;

// ===== Réception =================================================================
function recevoirEtat(texte) {
  const [mode, ...reste] = texte.split(" ");
  const cible = reste.join(" ") || null;
  const ancien = robot.etat;
  if (mode === ancien.mode && cible === ancien.cible) return;
  robot.noter(etatEnClair(mode, cible), mode === "ECHEC" ? "avertissement" : "info");
  // Début de cartographie : la position connue appartient à l'ancienne carte.
  if (mode === "CARTOGRAPHIE" && ancien.mode !== "CARTOGRAPHIE") oublierPosition();
  robot.etat = { mode, cible, texte };
  robot.emettre("etat", robot.etat, ancien);
}

function recevoirPoints(donnees) {
  robot.points = donnees.points || {};
  robot.patrouille = donnees.patrouille || [];
  robot.cartes = donnees.cartes || [];
  // Nouvelle carte chargée : l'ancienne position du robot n'a plus de sens.
  if (robot.carteNom && donnees.carte !== robot.carteNom) oublierPosition();
  robot.carteNom = donnees.carte;
  robot.emettre("points");
}

function recevoirCarte(message) {
  robot.carte = message;
  robot.emettre("carte");
}

// AMCL ne publie sa position qu'après un déplacement notable (~25 cm) : le robot
// avancerait par sauts. On retient l'écart carte → odométrie à chaque position
// reçue, puis on suit l'odométrie (fluide) entre deux mises à jour.
function recevoirPoseCarte(message) {
  const p = message.pose.pose;
  robot.pose = { x: p.position.x, y: p.position.y, t: lacet(p.orientation) };
  carteVersOdom = odomActuelle ? composer(robot.pose, inverser(odomActuelle)) : null;
  robot.emettre("pose");
}

function recevoirOdom(message) {
  const p = message.pose.pose;
  odomActuelle = { x: p.position.x, y: p.position.y, t: lacet(p.orientation) };
  robot.vitesse = { avance: message.twist.twist.linear.x, rotation: message.twist.twist.angular.z };
  robot.emettre("vitesse", robot.vitesse);
  if (carteVersOdom) {
    robot.pose = composer(carteVersOdom, odomActuelle);
    robot.emettre("pose");
  }
}

function oublierPosition() {
  robot.pose = null;
  carteVersOdom = null;
  robot.emettre("pose");
}

function changerVivant(valeur) {
  if (robot.vivant === valeur) return;
  robot.vivant = valeur;
  robot.emettre("vivant", valeur);
}

// Sans santé pendant SILENCE_MAX : le répartiteur est muet.
function surveillerSilence() {
  clearTimeout(minuterieSilence);
  minuterieSilence = setTimeout(() => changerVivant(false), SILENCE_MAX);
}

function recevoirSante(sante) {
  robot.sante = sante;
  changerVivant(true);
  surveillerSilence();
  robot.emettre("sante", sante);
}

function lireJson(texte) {
  try { return JSON.parse(texte); } catch { return null; }
}

// ===== Démarrage =================================================================
export function demarrerRobot() {
  // Messages rares, gardés même page cachée (garderCache) : on ne manque ni un
  // changement d'état ni une ligne du journal.
  const rare = { garderCache: true };
  liaison.topic("/argos/etat", T.chaine, rare).ecouter((m) => recevoirEtat(m.data));
  liaison.topic("/argos/points", T.chaine, rare).ecouter((m) => {
    const donnees = lireJson(m.data);
    if (donnees) recevoirPoints(donnees);
  });
  liaison.topic("/argos/journal", T.chaine, rare).ecouter((m) => {
    const message = lireJson(m.data);
    if (message) robot.noter(message.texte, message.niveau);
  });
  liaison.topic("/argos/sante", T.chaine).ecouter((m) => {
    const sante = lireJson(m.data);
    if (sante) recevoirSante(sante);
  });
  // Carte : /map en direct (cartographie), /argos/carte republiée sur « actualiser ».
  liaison.topic("/map", T.carte).ecouter(recevoirCarte);
  liaison.topic("/argos/carte", T.carte).ecouter(recevoirCarte);
  // Position : AMCL en navigation, SLAM Toolbox en cartographie, /argos/position
  // republiée sur « actualiser » (robot immobile).
  for (const nom of ["/amcl_pose", "/pose", "/argos/position"]) {
    liaison.topic(nom, T.pose).ecouter(recevoirPoseCarte);
  }
  // L'odométrie arrive très souvent : limitée à 10 messages/s (throttle_rate en ms).
  liaison.topic("/odom", T.odom, { throttle_rate: 100 }).ecouter(recevoirOdom);

  liaison.ecouter("connexion", () => {
    robot.emettre("connexion");
    surveillerSilence();               // la première santé doit arriver vite
  });
  liaison.ecouter("deconnexion", () => {
    clearTimeout(minuterieSilence);
    changerVivant(null);
    robot.emettre("deconnexion");
  });
  // Page cachée : la santé n'est plus écoutée (le robot cesse de la calculer).
  // Au retour, « en attente » jusqu'à la prochaine santé, puis actualisation.
  document.addEventListener("visibilitychange", () => {
    if (!liaison.connecte) return;
    if (document.hidden) { clearTimeout(minuterieSilence); changerVivant(null); }
    else surveillerSilence();
  });
}
