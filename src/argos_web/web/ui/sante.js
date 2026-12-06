// ui/sante.js : barre d'état du robot, dans l'en-tête. Un témoin par maillon :
// Liaison (la page atteint le robot), Robot (le répartiteur répond), Navigation,
// Localisation (le LiDAR colle à la carte),
// Placé, Roues, LiDAR, Obstacle (collision_monitor retient le robot), Tête. Vert = bon, orange = à faire, rouge = en panne,
// gris = inconnu. Un appui ouvre le détail : ce qui ne va pas et quoi faire.
// Le bandeau sous les onglets répète le problème le plus grave.
// En petit à droite des témoins : processeur du Pi (part des 4 cœurs) et température.

import { robot } from "../noyau/robot.js";
import { lisible } from "../noyau/textes.js";

// En dessous, le robot est peut-être perdu (bien placé : environ 90 %).
const LOCALISATION_SURE = 70;    // %

// Veille (économie de batterie) : navigation et LiDAR arrêtés exprès, pas en panne.
const EN_VEILLE = { niveau: "ok", valeur: "en veille", aide: "Arrêté ou ralenti pour économiser la "
  + "batterie. Toute commande réveille le robot (environ 5 s)." };

// Chaque témoin : (santé) → {niveau: ok|attention|panne|inconnu, valeur, aide}.
const TEMOINS = [
  { nom: "Liaison", court: "LIAISON", lire: () => robot.connecte
    ? { niveau: "ok", valeur: "établie", aide: "La page atteint le robot." }
    : { niveau: "panne", valeur: "coupée", aide: "La page n'atteint pas le robot. Vérifiez qu'il est "
        + "allumé et que cet appareil est sur le même Wi-Fi. Nouvel essai toutes les 3 s." } },
  { nom: "Robot", court: "ROBOT", lire: (s) => {
    if (!robot.connecte) return inconnu();
    if (robot.vivant === null) return { niveau: "inconnu", valeur: "en attente",
      aide: "Attente de la première réponse du robot…" };
    if (!robot.vivant) return { niveau: "panne", valeur: "muet", aide: "Le programme principal du "
      + "robot (répartiteur) ne répond pas : les commandes ne seront pas exécutées. Relancer le robot." };
    if (s.occupe) return { niveau: "attention", valeur: "occupé", aide: `Le robot traite « ${lisible(s.occupe.texte)} » `
      + `depuis ${Math.round(s.occupe.depuis)} s. Les commandes suivantes attendent leur tour.` };
    return { niveau: "ok", valeur: "répond", aide: "Le robot reçoit les commandes et y répond." };
  } },
  { nom: "Navigation", court: "NAV", lire: (s) => {
    if (!robot.vivant) return inconnu();
    if (s.veille) return EN_VEILLE;
    if (s.navigation === null) return inconnu();
    if (s.navigation === "active") return { niveau: "ok", valeur: "prête", aide: "Le robot accepte les destinations." };
    if (s.navigation === "inactive") return { niveau: "attention", valeur: "en attente", aide: "La navigation "
      + "attend que le robot soit placé. S'il a été placé et refuse les destinations : Service, Réglages, "
      + "« Redémarrer la navigation »." };
    return { niveau: "panne", valeur: "absente", aide: "La navigation (Nav2) n'est pas démarrée. Relancer le robot." };
  } },
  { nom: "Placé", court: "PLACÉ", lire: (s) => {
    if (!robot.vivant) return inconnu();
    if (robot.etat.mode === "CARTOGRAPHIE") return { niveau: "ok", valeur: "carte en cours", aide: "En "
      + "cartographie, le robot se situe sur la carte qu'il dessine." };
    return s.place ? { niveau: "ok", valeur: "oui", aide: "Le robot sait où il est sur la carte." }
      : { niveau: "attention", valeur: "non", aide: "Le robot ne sait pas où il est : Service, « Placer le "
        + "robot », puis appuyer sur la carte là où il se trouve et glisser vers où il regarde." };
  } },
  // Localisation : part des points du LiDAR qui tombent sur les murs de la carte, à
  // la position où le robot se croit (mesurée robot à l'arrêt). Bien placé : environ
  // 90 % ; perdu : environ 50 % (mesuré, essais/navigation/README.md, problème 8).
  { nom: "Localisation", court: "LOC", lire: (s) => {
    if (!robot.vivant) return inconnu();
    if (robot.etat.mode === "CARTOGRAPHIE") return { niveau: "ok", valeur: "carte en cours", aide: "En "
      + "cartographie, la carte se dessine autour du robot." };
    if (!s.place || s.localisation == null) return { niveau: "inconnu", valeur: "?", aide: "Mesurée "
      + "quand le robot est placé et à l'arrêt (toutes les 5 s)." };
    if (s.localisation >= LOCALISATION_SURE) return { niveau: "ok", valeur: `${s.localisation} %`,
      aide: `Le LiDAR colle à la carte : ${s.localisation} % de ses points tombent sur les murs.` };
    return { niveau: "attention", valeur: `${s.localisation} %`, aide: `Seulement ${s.localisation} % `
      + "des points du LiDAR tombent sur les murs : le robot se croit peut-être ailleurs. "
      + "Service, « Placer le robot » là où il est vraiment." };
  } },
  { nom: "Roues", court: "ROUES", lire: (s) => {
    if (!robot.vivant) return inconnu();
    if (s.veille) return EN_VEILLE;    // odométrie ralentie (2 Hz) en veille
    return s.roues ? { niveau: "ok", valeur: "ok", aide: "La carte moteurs répond (odométrie reçue)." }
      : { niveau: "panne", valeur: "muettes", aide: "Pas d'odométrie : carte moteurs éteinte ou débranchée. "
        + "Le robot ne peut pas rouler." };
  } },
  { nom: "LiDAR", court: "LIDAR", lire: (s) => {
    if (!robot.vivant) return inconnu();
    if (s.veille) return EN_VEILLE;
    return s.lidar ? { niveau: "ok", valeur: "ok", aide: "Le LiDAR envoie ses mesures." }
      : { niveau: "panne", valeur: "muet", aide: "Pas de mesure du LiDAR : câble ou pilote. Sans lui, pas "
        + "de navigation ni de cartographie." };
  } },
  // Obstacle : collision_monitor (Nav2) ralentit ou arrête le robot devant ce que voit
  // le LiDAR (trajets, cartographie, Manuel avec LiDAR ; pas en Manuel libre).
  { nom: "Obstacle", court: "OBST", lire: (s) => {
    if (!robot.vivant || s.obstacle == null) return inconnu();
    if (s.obstacle) return { niveau: "attention", valeur: "proche", aide: "Un obstacle vu par le LiDAR "
      + "est proche : le robot ralentit, ou s'arrête juste avant (sauf en Manuel libre)." };
    return { niveau: "ok", valeur: "dégagé", aide: "Rien ne retient le robot. En Manuel libre, "
      + "rien ne le retiendrait : seul le Manuel avec LiDAR ralentit devant les obstacles." };
  } },
  { nom: "Tête", court: "TÊTE", lire: (s) => {
    if (!robot.vivant) return inconnu();
    if (s.tete === "ok") return { niveau: "ok", valeur: "ok", aide: "L'ESP32 de la tête répond." };
    if (s.tete === "muette") return { niveau: "panne", valeur: "muette", aide: "L'ESP32 de la tête ne "
      + "répond plus : vérifier son câble USB. La tête ne bougera pas." };
    return { niveau: "panne", valeur: "absente", aide: "Le programme de la tête ne tourne pas (ESP32 "
      + "introuvable ?). Il se relance seul toutes les 3 s." };
  } },
];

// Au-delà de 85 °C, le Pi 5 ralentit de lui-même : on prévient dès 80 °C.
const TEMPERATURE_CHAUDE = 80;   // °C
const CHARGE_HAUTE = 90;         // % du Pi entier

// Processeur et température : null si le robot ne les donne pas (robot muet, ou
// ancien répartiteur). Pas un témoin : une mesure, en orange seulement si trop haute.
function lireProcesseur(s) {
  if (!robot.vivant || s.processeur == null) return null;
  const chaud = s.temperature != null && s.temperature >= TEMPERATURE_CHAUDE;
  const niveau = chaud || s.processeur >= CHARGE_HAUTE ? "attention" : "ok";
  const court = `CPU ${s.processeur} %` + (s.temperature != null ? ` · ${s.temperature} °C` : "");
  return { nom: "Processeur", court, niveau, valeur: court.replace("CPU ", ""),
    aide: chaud ? "Le Pi chauffe : au-delà de 85 °C il ralentit, et la navigation avec. Vérifier son "
      + "ventilateur et l'aération." : "Part du Pi utilisée (ses 4 cœurs) et température du processeur." };
}

function inconnu() {
  return { niveau: "inconnu", valeur: "?", aide: "Inconnu tant que le robot ne répond pas." };
}

let barre, detail, bandeau;

export function demarrerSante(elementBarre, elementBandeau) {
  barre = elementBarre;
  bandeau = elementBandeau;
  detail = document.createElement("div");
  detail.className = "sante-detail";
  detail.hidden = true;
  detail.id = "sante-detail";
  barre.after(detail);
  barre.setAttribute("aria-controls", detail.id);
  barre.setAttribute("aria-expanded", "false");
  barre.addEventListener("click", () => ouvrir(detail.hidden));
  document.addEventListener("click", (e) => {
    if (!detail.hidden && !detail.contains(e.target) && !barre.contains(e.target)) ouvrir(false);
  });
  for (const evenement of ["connexion", "deconnexion", "vivant", "sante", "etat"]) {
    robot.ecouter(evenement, afficher);
  }
  afficher();
}

export function ouvrir(oui) {
  detail.hidden = !oui;
  barre.setAttribute("aria-expanded", String(oui));
}

function afficher() {
  const sante = robot.sante || {};
  const lus = TEMOINS.map((t) => ({ ...t, ...t.lire(sante) }));
  const processeur = lireProcesseur(sante);
  barre.replaceChildren(...lus.map((t) => {
    const temoin = document.createElement("span");
    temoin.className = "temoin";
    temoin.dataset.niveau = t.niveau;
    temoin.dataset.nom = t.nom;
    temoin.textContent = t.court;
    temoin.title = `${t.nom} : ${t.valeur}`;
    return temoin;
  }));
  if (processeur) {
    const mesure = document.createElement("span");
    mesure.className = "mesures";
    mesure.dataset.niveau = processeur.niveau;
    mesure.textContent = processeur.court;
    mesure.title = processeur.aide;
    barre.append(mesure);
  }
  barre.dataset.pire = ["panne", "attention", "inconnu", "ok"].find((n) => lus.some((t) => t.niveau === n));
  barre.setAttribute("aria-label", "État du robot : " + lus.map((t) => `${t.nom} ${t.valeur}`).join(", "));

  detail.replaceChildren(...[...lus, ...(processeur ? [processeur] : [])].map((t) => {
    const ligne = document.createElement("div");
    ligne.className = "ligne-sante";
    ligne.dataset.niveau = t.niveau;
    const tete = document.createElement("div");
    tete.className = "tete-ligne";
    const nom = document.createElement("strong");
    nom.textContent = t.nom;
    const valeur = document.createElement("span");
    valeur.className = "valeur";
    valeur.textContent = t.valeur;
    tete.append(nom, valeur);
    const aide = document.createElement("p");
    aide.className = "aide";
    aide.textContent = t.aide;
    ligne.append(tete, aide);
    return ligne;
  }));

  // Bandeau : le problème qui empêche tout le reste (liaison, puis répartiteur).
  const bloquant = lus.slice(0, 2).find((t) => t.niveau === "panne");
  bandeau.hidden = !bloquant;
  if (bloquant) bandeau.textContent = bloquant.aide;
  // Classes de la page : commandes grisées hors ligne et tant que le robot n'a pas
  // donné signe de vie. Robot muet : elles restent utilisables (un toast dira
  // qu'il ne répond pas), pour ne pas bloquer la page si seule la santé manque.
  document.body.classList.toggle("deconnecte", !robot.connecte);
  document.body.classList.toggle("robot-attente", robot.connecte && robot.vivant === null);
  document.body.classList.toggle("robot-muet", robot.connecte && robot.vivant === false);
}
