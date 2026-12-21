// panneaux/suivi.js : rôle Suivi (le robot suit la personne choisie sur la page).
// « Suis-moi » : le robot ne bouge pas encore. La page montre l'image de la caméra, un
// cadre numéroté sur chaque personne vue ; la plus proche est proposée (cadre plein).
// Toucher un cadre, ou « C'est moi » pour la personne proposée : le robot l'apprend et
// la suit, n'importe où, sans carte. « Changer de personne » revient au choix. STOP (ou
// Espace) l'arrête aussitôt.
// La page n'est que l'interface : une fois la personne choisie, le suivi ne dépend pas
// d'elle (page fermée, écran éteint : il continue). La personne est le signe de
// présence : le robot s'arrête quand il ne la voit plus (roles/suivi.py).
// Ce que voit le robot (/argos/regard/cible, nœud « regard ») n'est reçu que pendant un
// suivi, panneau affiché : 10 fois par seconde pendant le choix (les cadres suivent les
// personnes), 2 fois ensuite. L'image n'est demandée que pendant le choix.

import { liaison } from "../noyau/liaison.js";
import { brancher, envoyer } from "../noyau/commandes.js";
import { clavier } from "../ui/clavier.js";
import { Flux } from "../outils/flux.js";

// ----- Liaison avec le robot --------------------------------------------------
const COMMANDE_ENTRER = "suivre";               // commande au répartiteur (aussi : changer)
const COMMANDE_CHOISIR = "choisir";             // « choisir <numéro> »
const COMMANDE_STOP = "repos";                  // passe devant les autres commandes
const TOPIC_CIBLE = "/argos/regard/cible";      // texte JSON (argos_vision/cible.py)
const PERIODE_SUIVI = 500;                      // ms entre deux messages du regard reçus
const PERIODE_CHOIX = 100;                      // pendant le choix : les cadres bougent

let robot, flux, arreterCible = null, periodeCible = 0, proposee = null;
const cadres = new Map();                       // numéro de la personne → son bouton
const $ = (id) => document.getElementById(id);
const virgule = (v, n) => v.toFixed(n).replace(".", ",");

function initialiser(r) {
  robot = r;
  flux = new Flux($("suivi-video"), afficherFlux);
  brancher($("btn-suis-moi"), () => COMMANDE_ENTRER);
  brancher($("btn-suivi-changer"), () => COMMANDE_ENTRER);
  brancher($("btn-suivi-moi"), () => proposee !== null && `${COMMANDE_CHOISIR} ${proposee}`);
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
// « SUIVI choix » : personne n'est encore choisi (roles/suivi.py).
function enChoix() { return enSuivi() && robot.etat.cible === "choix"; }

// ===== Affichage =================================================================
// Appelée à chaque changement : regard écouté, image, boutons, textes.
function maj() {
  const suivi = enSuivi(), choix = enChoix();
  // Regard et image : seulement s'il y a quelqu'un pour les voir.
  const regarde = suivi && !document.hidden && robot.visible === "suivi";
  ecouterCible(regarde ? (choix ? PERIODE_CHOIX : PERIODE_SUIVI) : 0);
  if (regarde && choix) flux.demarrer(); else flux.arreter();

  $("btn-suis-moi").hidden = suivi;
  $("btn-suis-moi").disabled = !robot.connecte || robot.vivant !== true;
  $("btn-suivi-stop").hidden = $("suivi-touche-stop").hidden = !suivi;
  $("btn-suivi-changer").hidden = !suivi || choix;
  $("suivi-choix").hidden = !choix;
  $("suivi-vue").hidden = !suivi || choix;
  if (!choix) dessinerCadres([], null);
  if (suivi) {
    // Rien reçu du regard encore (début du suivi, ou panneau à peine affiché).
    if (!$("suivi-vue").dataset.mode) afficherCible('{"mode": "chargement"}');
    return;
  }
  delete $("suivi-vue").dataset.mode;
  $("suivi-titre").textContent = !robot.connecte ? "Robot hors ligne" : "Suivre une personne";
  $("suivi-texte").textContent = !robot.connecte
    ? "La page se reconnecte toute seule dès que le robot répond."
    : "Placez-vous devant le robot, à 1 ou 2 m, puis appuyez. Vous choisirez sur l'image "
      + "la personne à suivre ; il la suivra partout, sans carte, et s'arrêtera s'il la perd de vue.";
}

// S'abonne au regard au rythme voulu (0 : désabonné).
function ecouterCible(periode) {
  if (periode === periodeCible) return;
  if (arreterCible) { arreterCible(); arreterCible = null; }
  periodeCible = periode;
  if (!periode) return;
  arreterCible = liaison.topic(TOPIC_CIBLE, "std_msgs/msg/String",
    { throttle_rate: periode, queue_length: 1 }).ecouter((m) => afficherCible(m.data));
}

// Ce que voit le robot, en une phrase et un chiffre (et les cadres pendant le choix).
function afficherCible(texte) {
  let cible;
  try { cible = JSON.parse(texte); } catch { return; }
  const personnes = typeof cible.personnes === "number" ? cible.personnes : null;
  const titres = {
    chargement: ["Il ouvre les yeux…", "Restez devant lui."],
    panne: ["Vision en panne", "Le détail est dans le journal. Le suivi va s'arrêter."],
    choix: personnes ? ["Qui suivre ?", "Touchez la personne à suivre, ou « C'est moi » "
      + "pour celle au cadre plein. Il ne roule pas avant."]
      : ["Qui suivre ?", "Personne en vue : placez-vous devant le robot, à 1 ou 2 m."],
    cherche: ["Il vous cherche", "Mettez-vous face à lui, à moins de 5 m."],
    suit: cible.sure === false ? ["Il hésite", "Il vous regarde sans avancer : est-ce bien vous ?"]
      : ["Il vous suit", "Il garde environ 1,5 m. STOP l'arrête tout de suite."],
  };
  const [titre, aide] = titres[cible.mode] || ["…", ""];
  $("suivi-titre").textContent = titre;
  $("suivi-texte").textContent = aide;
  $("suivi-distance").textContent = typeof cible.distance === "number"
    ? `${virgule(cible.distance, 1)} m` : "--";
  $("suivi-personnes").textContent = personnes === null ? "--" : String(personnes);
  $("suivi-vue").dataset.mode = cible.mode;
  if (enChoix() && cible.mode === "choix") dessinerCadres(cible.pistes || [], cible.proposee);
}

// Un bouton par personne : [numéro, x1, y1, x2, y2, distance], en fraction de l'image.
// Les boutons sont gardés d'un message à l'autre : un doigt posé n'est pas perdu.
function dessinerCadres(pistes, propose) {
  proposee = typeof propose === "number" ? propose : null;
  const vus = new Set();
  const pc = (v) => `${(100 * Math.min(1, Math.max(0, v))).toFixed(1)}%`;
  for (const [numero, x1, y1, x2, y2, distance] of pistes) {
    vus.add(numero);
    let bouton = cadres.get(numero);
    if (!bouton) {
      bouton = document.createElement("button");
      bouton.type = "button";
      bouton.className = "commande";
      bouton.dataset.numero = numero;
      bouton.append(document.createElement("span"));
      bouton.firstChild.textContent = numero;
      bouton.addEventListener("click", () => envoyer(`${COMMANDE_CHOISIR} ${numero}`));
      $("suivi-cadres").append(bouton);
      cadres.set(numero, bouton);
    }
    Object.assign(bouton.style, { left: pc(x1), top: pc(y1), width: pc(x2 - x1), height: pc(y2 - y1) });
    bouton.setAttribute("aria-pressed", String(numero === proposee));
    bouton.setAttribute("aria-label", `Suivre la personne ${numero}`
      + (typeof distance === "number" ? `, à ${virgule(distance, 1)} m` : ""));
  }
  for (const [numero, bouton] of cadres) {
    if (!vus.has(numero)) { bouton.remove(); cadres.delete(numero); }
  }
  $("btn-suivi-moi").disabled = proposee === null;
}

function afficherFlux(etat) {
  const message = $("suivi-message-video");
  message.hidden = etat === "direct";
  message.textContent = etat === "erreur" ? "IMAGE INDISPONIBLE · NOUVEL ESSAI DANS 3 S"
    : etat === "attente" ? "ALLUMAGE DE LA CAMÉRA…" : "IMAGE DE LA CAMÉRA";
  // Les cadres sont en fraction de l'image : l'écran prend les proportions de l'image.
  const image = $("suivi-video");
  if (etat === "direct" && image.naturalWidth > 0) {
    $("suivi-ecran").style.aspectRatio = `${image.naturalWidth} / ${image.naturalHeight}`;
  }
}

export default {
  role: "suivi",
  titre: "Suivi",
  modes: ["SUIVI"],
  initialiser,
  montrer: maj,
  // Appelée avant le changement de panneau : on lâche le regard et l'image tout de suite.
  cacher() {
    ecouterCible(0);
    flux.arreter();
  },
};
