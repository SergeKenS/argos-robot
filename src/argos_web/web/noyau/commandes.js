// noyau/commandes.js : envoyer une commande au robot et dire à l'utilisateur ce
// qu'elle est devenue. Chaque commande porte un identifiant ; le répartiteur
// répond « reçu » tout de suite, puis « ok », « refus » ou « erreur » (format :
// src/argos_mission/argos_mission/protocole.py). Un toast suit la commande :
//   Envoyée… → Reçue… → fait / refusé (raison) / erreur (raison)
// Sans « reçu » en 3 s : « le robot ne répond pas ». Liaison coupée avant la
// réponse : « résultat inconnu ». Rien ne reste muet.
//
//   await envoyer("appel couloir")      → {statut, texte, etat}
//   brancher(bouton, () => "base")      bouton occupé tant que la réponse n'est pas là

import { liaison } from "./liaison.js";
import { robot } from "./robot.js";
import { toasts } from "../ui/toasts.js";
import { commandeEnClair, succesEnClair, lisible } from "./textes.js";

const DELAI_RECU = 3000;        // ms sans « reçu » : le robot ne répond pas
const DELAI_ABANDON = 15000;    // ms sans « reçu » : on cesse d'attendre
const DELAI_LONG = 20000;       // ms après « reçu » : toujours en cours, on le dit
const SOUVENIR = 60000;         // ms : une commande abandonnée peut encore recevoir sa réponse

const SESSION = Math.random().toString(36).slice(2, 6);   // distingue deux pages ouvertes
let numero = 0;
const enAttente = new Map();    // identifiant → commande en cours
const abandonnees = new Map();  // identifiant → commande abandonnée (réponse tardive possible)
let topicCommande = null;

const STATUTS_TOAST = { ok: "ok", refus: "refus", erreur: "erreur" };

export function demarrerCommandes() {
  topicCommande = liaison.topic("/argos/commande", "std_msgs/msg/String");
  topicCommande.annoncer();
  liaison.topic("/argos/reponse", "std_msgs/msg/String", { garderCache: true }).ecouter((m) => {
    let reponse = null;
    try { reponse = JSON.parse(m.data); } catch { return; }
    if (!reponse) return;
    if (enAttente.has(reponse.id)) recevoir(reponse);
    else if (abandonnees.has(reponse.id)) recevoirTardive(reponse);
  });
  // Robot devenu muet après avoir accusé réception : la réponse ne viendra peut-être
  // jamais (répartiteur arrêté). On ne laisse ni toast « en cours » ni bouton occupé.
  robot.ecouter("vivant", (vivant) => {
    if (vivant !== false) return;
    for (const [id, commande] of enAttente) {
      if (!commande.recu) continue;
      commande.toast?.changer("erreur", commande.titre,
        "Le robot ne répond plus : résultat inconnu. Regardez son état quand il reviendra.");
      oublier(id, commande);
      terminer(id, { statut: "inconnu", texte: "" });
    }
  });
  liaison.ecouter("deconnexion", () => {
    for (const [id, commande] of enAttente) {
      terminer(id, { statut: "inconnu", texte: "" });
      oublier(id, commande);
      commande.toast?.changer("erreur", commande.titre,
        "Liaison perdue avant la réponse : résultat inconnu. Regardez l'état du robot une fois reconnecté.");
    }
  });
}

// Garde la commande un moment : si sa réponse arrive quand même, le toast le dira.
function oublier(id, commande) {
  abandonnees.set(id, commande);
  setTimeout(() => abandonnees.delete(id), SOUVENIR);
}

function recevoirTardive(reponse) {
  const commande = abandonnees.get(reponse.id);
  if (reponse.statut === "recu") return;
  abandonnees.delete(reponse.id);
  const statut = STATUTS_TOAST[reponse.statut] || "erreur";
  const texte = statut === "ok" ? `Exécutée finalement (réponse tardive). ${reponse.texte || ""}`.trim()
    : `Réponse tardive : ${reponse.texte || reponse.statut}.`;
  if (commande.toast) commande.toast.changer(statut, commande.titre, texte);
  else if (!commande.silencieux) toasts.afficher(statut, commande.titre, texte);
}

function terminer(id, reponse) {
  const commande = enAttente.get(id);
  if (!commande) return;
  clearTimeout(commande.minuterieRecu);
  clearTimeout(commande.minuterieAbandon);
  clearTimeout(commande.minuterieLongue);
  enAttente.delete(id);
  commande.resoudre(reponse);
}

function recevoir(reponse) {
  const commande = enAttente.get(reponse.id);
  if (reponse.statut === "recu") {
    commande.recu = true;
    clearTimeout(commande.minuterieRecu);
    clearTimeout(commande.minuterieAbandon);
    const occupe = robot.sante && robot.sante.occupe;
    commande.toast?.changer("en-cours", commande.titre,
      occupe ? `Reçue. Le robot termine d'abord : ${lisible(occupe.texte)}.` : "Reçue par le robot…");
    commande.minuterieLongue = setTimeout(() => {
      commande.toast?.changer("en-cours", commande.titre, "Toujours en cours : le robot est occupé.");
    }, DELAI_LONG);
    return;
  }
  const statut = STATUTS_TOAST[reponse.statut] || "erreur";
  const texte = reponse.texte || (statut === "ok" ? succesEnClair(commande.texte) : "");
  let toast = commande.toast;
  if (toast) toast.changer(statut, commande.titre, texte);
  else if (statut !== "ok" && !commande.silencieux) toast = toasts.afficher(statut, commande.titre, texte);
  if (toast && statut !== "ok") proposerRemede(toast, commande.texte);
  terminer(reponse.id, reponse);
}

// Déplacement refusé : la santé dit souvent pourquoi. Le toast propose alors le
// geste qui répare, au lieu de laisser chercher le bon bouton dans les réglages.
const DEPLACEMENTS = ["appel", "base", "patrouille"];
function proposerRemede(toast, texte) {
  const s = robot.sante;
  if (!s || !DEPLACEMENTS.includes(texte.split(" ")[0])) return;
  if (!s.place) {
    toast.proposer("Placer le robot", () => document.dispatchEvent(new Event("placer-robot")));
  } else if (s.navigation === "inactive") {
    toast.proposer("Redémarrer la navigation", () => envoyer("redemarrer_navigation"));
  }
}

// Envoie « texte » au répartiteur. Promesse résolue par la réponse finale :
// statut « ok », « refus », « erreur », ou côté page « non_envoyee »,
// « sans_reponse », « inconnu ». silencieux : aucun toast (ex. « actualiser »).
export function envoyer(texte, { silencieux = false } = {}) {
  return new Promise((resoudre) => {
    const titre = commandeEnClair(texte);
    if (!liaison.connecte || !topicCommande) {
      if (!silencieux) toasts.afficher("erreur", titre, "Pas de liaison avec le robot : commande non envoyée.");
      resoudre({ statut: "non_envoyee", texte: "" });
      return;
    }
    const id = `${SESSION}-${++numero}`;
    const commande = { texte, titre, silencieux, resoudre, recu: false,
      toast: silencieux ? null : toasts.afficher("en-cours", titre, "Envoyée…") };
    commande.minuterieRecu = setTimeout(() => {
      commande.toast?.changer("erreur", titre,
        "Le robot ne répond pas : son programme principal est arrêté ou bloqué. "
        + "Ce message se mettra à jour si la réponse arrive.");
    }, DELAI_RECU);
    commande.minuterieAbandon = setTimeout(() => {
      // La page cesse d'attendre. Si le robot la traite quand même plus tard (un
      // déplacement trop vieux est refusé, « repos » et « veille » passent toujours), le toast le dira.
      commande.toast?.changer("erreur", titre,
        "Aucune réponse du robot : commande abandonnée. Vérifiez qu'il est allumé et démarré.");
      oublier(id, commande);
      terminer(id, { statut: "sans_reponse", texte: "" });
    }, DELAI_ABANDON);
    enAttente.set(id, commande);
    topicCommande.publier({ data: JSON.stringify({ id, texte }) });
  });
}

// Bouton qui envoie une commande. texteDe() donne la commande (ou une promesse,
// ex. après une confirmation ; null = rien à envoyer). Le bouton est marqué
// occupé jusqu'à la réponse, pour qu'on ne l'envoie pas deux fois.
export function brancher(bouton, texteDe, apres = null) {
  bouton.addEventListener("click", async () => {
    if (bouton.dataset.attente !== undefined) return;
    const texte = await texteDe();
    if (!texte) return;
    bouton.dataset.attente = "";
    bouton.setAttribute("aria-busy", "true");
    try {
      const reponse = await envoyer(texte);
      if (apres) apres(reponse);
    } finally {
      delete bouton.dataset.attente;
      bouton.removeAttribute("aria-busy");
    }
  });
}

// Appel d'un service ROS avec le même retour visible (ex. la marge de sécurité).
export async function appelerService(titre, nom, type, requete) {
  const toast = toasts.afficher("en-cours", titre, "Envoyé…");
  try {
    const reponse = await liaison.service(nom, type, requete);
    return { toast, reponse };
  } catch (erreur) {
    toast.changer("erreur", titre, `Échec : ${erreur.message}.`);
    return { toast, reponse: null };
  }
}

// Nombre de commandes qui attendent une réponse (tests, débogage).
export function commandesEnAttente() { return enAttente.size; }
