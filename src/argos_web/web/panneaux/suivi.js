// panneaux/suivi.js : rôle Suivi (le robot suit la personne qui est devant lui).
// « Suis-moi » : se placer devant le robot, à 1 ou 2 m, puis appuyer. Le robot la
// reconnaît et la suit, n'importe où, sans carte. STOP (ou Espace) l'arrête aussitôt.
// La page n'est que l'interface : une fois lancé, le suivi ne dépend pas d'elle (page
// fermée, écran éteint : il continue). La personne est le signe de présence : le robot
// s'arrête quand il ne la voit plus (roles/suivi.py).
// Ce que voit le robot (/argos/regard/cible, nœud « regard ») s'affiche, reçu au plus
// deux fois par seconde, et seulement pendant un suivi, panneau affiché.

import { liaison } from "../noyau/liaison.js";
import { brancher } from "../noyau/commandes.js";
import { clavier } from "../ui/clavier.js";

// ----- Liaison avec le robot --------------------------------------------------
const COMMANDE_ENTRER = "suivre";               // commande au répartiteur
const COMMANDE_STOP = "repos";                  // passe devant les autres commandes
const TOPIC_CIBLE = "/argos/regard/cible";      // texte JSON (argos_vision/cible.py)
const PERIODE_CIBLE = 500;                      // ms entre deux messages du regard reçus

let robot, arreterCible = null;
const $ = (id) => document.getElementById(id);
const virgule = (v, n) => v.toFixed(n).replace(".", ",");

function initialiser(r) {
  robot = r;
  brancher($("btn-suis-moi"), () => COMMANDE_ENTRER);
  brancher($("btn-suivi-stop"), () => COMMANDE_STOP);

  robot.ecouter("connexion", maj);
  robot.ecouter("deconnexion", maj);
  robot.ecouter("etat", maj);
  robot.ecouter("vivant", maj);
  document.addEventListener("visibilitychange", maj);

  // Clavier (ui/clavier.js) : Espace = STOP, seulement ce panneau affiché.
  clavier.enregistrer("suivi", {
    appuyer(code) {
      if (code !== "Space" || !enSuivi()) return false;
      $("btn-suivi-stop").click();
      return true;
    },
    prend: (code) => code === "Space" && enSuivi(),
    relacher() {},
  });
  maj();
}

function enSuivi() { return robot.connecte && robot.etat.mode === "SUIVI"; }

// ===== Affichage =================================================================
// Appelée à chaque changement : regard écouté, boutons, textes.
function maj() {
  const suivi = enSuivi(), visible = !document.hidden;
  // Regard : seulement s'il y a quelqu'un pour le lire.
  const regarde = suivi && visible && robot.visible === "suivi";
  if (regarde && !arreterCible) {
    arreterCible = liaison.topic(TOPIC_CIBLE, "std_msgs/msg/String",
      { throttle_rate: PERIODE_CIBLE, queue_length: 1 }).ecouter((m) => afficherCible(m.data));
  } else if (!regarde && arreterCible) {
    arreterCible();
    arreterCible = null;
  }

  $("btn-suis-moi").hidden = suivi;
  $("btn-suis-moi").disabled = !robot.connecte || robot.vivant !== true;
  $("btn-suivi-stop").hidden = $("suivi-touche-stop").hidden = !suivi;
  $("suivi-vue").hidden = !suivi;
  if (suivi) {
    // Rien reçu du regard encore (début du suivi, ou panneau à peine affiché).
    if (!$("suivi-vue").dataset.mode) afficherCible('{"mode": "chargement"}');
    return;
  }
  delete $("suivi-vue").dataset.mode;
  $("suivi-titre").textContent = !robot.connecte ? "Robot hors ligne" : "Suivre une personne";
  $("suivi-texte").textContent = !robot.connecte
    ? "La page se reconnecte toute seule dès que le robot répond."
    : "Placez-vous devant le robot, à 1 ou 2 m, puis appuyez. Il vous suivra partout, "
      + "sans carte, et s'arrêtera s'il vous perd de vue.";
}

// Ce que voit le robot, en une phrase et un chiffre.
function afficherCible(texte) {
  let cible;
  try { cible = JSON.parse(texte); } catch { return; }
  const titres = {
    chargement: ["Il ouvre les yeux…", "Restez devant lui."],
    panne: ["Vision en panne", "Le détail est dans le journal. Le suivi va s'arrêter."],
    cherche: ["Il vous cherche", "Mettez-vous face à lui, à moins de 5 m."],
    suit: cible.sure === false ? ["Il hésite", "Il vous regarde sans avancer : est-ce bien vous ?"]
      : ["Il vous suit", "Il garde environ 1 m. STOP l'arrête tout de suite."],
  };
  const [titre, aide] = titres[cible.mode] || ["…", ""];
  $("suivi-titre").textContent = titre;
  $("suivi-texte").textContent = aide;
  $("suivi-distance").textContent = typeof cible.distance === "number"
    ? `${virgule(cible.distance, 1)} m` : "--";
  $("suivi-personnes").textContent = typeof cible.personnes === "number"
    ? String(cible.personnes) : "--";
  $("suivi-vue").dataset.mode = cible.mode;
}

export default {
  role: "suivi",
  titre: "Suivi",
  modes: ["SUIVI"],
  initialiser,
  montrer: maj,
  // Appelée avant le changement de panneau : on lâche le regard tout de suite.
  cacher() {
    if (arreterCible) { arreterCible(); arreterCible = null; }
  },
};
