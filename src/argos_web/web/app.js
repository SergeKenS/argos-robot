// app.js : démarrage de la page et ce qui est commun à tous les panneaux.
//   - noyau/ : liaison avec le robot, données partagées, commandes avec réponse ;
//   - ui/ : barre d'état du robot, toasts, dialogue, clavier, journal ;
//   - ici : onglets (un par rôle), menu, en-tête, panneau visible.
// Chaque panneau (dossier panneaux/) ne parle qu'au noyau, jamais à ROS.

import { liaison } from "./noyau/liaison.js";
import { robot, demarrerRobot } from "./noyau/robot.js";
import { demarrerCommandes, envoyer, brancher } from "./noyau/commandes.js";
import { etatEnClair } from "./noyau/textes.js";
import { demarrerSante, ouvrir as ouvrirSante } from "./ui/sante.js";
import { demarrerJournal, deplacerJournal } from "./ui/journal.js";
import { confirmer } from "./ui/dialogue.js";
import { clavier } from "./ui/clavier.js";
import service from "./panneaux/service.js";
import cartographie from "./panneaux/cartographie.js";
import manuel from "./panneaux/manuel.js";
import suivi from "./panneaux/suivi.js";

// Ajouter un rôle à la page = un fichier dans panneaux/ + une ligne ici + sa section dans index.html.
const PANNEAUX = [service, cartographie, manuel, suivi];
// Rôles annoncés mais pas encore écrits (onglet grisé).
const BIENTOT = [];

// « actualiser » : le robot republie état, points, position et carte pour une page
// qui arrive (rosbridge ne transmet pas toujours le dernier message gardé).
const ESSAIS_ACTUALISER = 5;

const $ = (id) => document.getElementById(id);

// ===== Connexion et actualisation ===============================================
// La première santé prouve que le robot entend la page : on demande alors
// l'actualisation, et on recommence tant qu'elle n'a pas abouti.
let actualise = false;
async function actualiser() {
  for (let essai = 0; essai < ESSAIS_ACTUALISER && robot.connecte; essai++) {
    const reponse = await envoyer("actualiser", { silencieux: true });
    if (reponse.statut === "ok") { actualise = true; return; }
  }
}

function surConnexion() {
  actualise = false;
  for (const e of [$("tiroir-liaison")]) e.textContent = "LIAISON OK";
  robot.noter("Connecté au robot.");
}
function surDeconnexion() {
  actualise = false;
  $("tiroir-liaison").textContent = "HORS LIGNE";
  robot.noter("Liaison perdue, nouvel essai toutes les 3 s.", "avertissement");
}

// ===== État du robot → en-tête et panneau visible ===============================
function surEtat(etat, ancien) {
  const panneau = panneauDuMode(etat.mode);
  afficherEtiquette(etat.mode === "ECHEC" ? "ÉCHEC" : etat.mode, panneau, etat.mode === "ECHEC");
  for (const bouton of boutonsDeRole()) {
    if (panneau && bouton.dataset.role === panneau.role) bouton.dataset.actif = "";
    else delete bouton.dataset.actif;
  }
  // Le robot change de rôle : la page montre le panneau qui correspond.
  if (panneau && etat.mode !== ancien.mode) montrer(panneau.role);
}

// Étiquette de l'en-tête (et sa copie dans le menu) : le rôle actif, d'un seul mot.
function afficherEtiquette(texte, panneau, echec = false) {
  for (const etiquette of [$("etiquette-etat"), $("tiroir-etiquette")]) {
    etiquette.textContent = texte;
    etiquette.dataset.role = panneau ? panneau.role : "";
    if (echec) etiquette.dataset.echec = ""; else delete etiquette.dataset.echec;
    etiquette.title = robot.etat.mode ? etatEnClair(robot.etat.mode, robot.etat.cible)
      : "État du robot pas encore reçu";
  }
}

function panneauDuMode(mode) {
  return PANNEAUX.find((p) => p.modes.includes(mode)) || null;
}

// ===== Onglets et menu ==========================================================
// Les onglets (en haut) et le menu (à gauche) sont faits à partir de la même liste.
function construireOnglets() {
  for (const nav of [$("onglets"), $("tiroir-roles")]) {
    for (const p of PANNEAUX) {
      const bouton = document.createElement("button");
      bouton.type = "button";
      bouton.textContent = p.titre;
      bouton.dataset.role = p.role;
      bouton.setAttribute("aria-pressed", "false");
      bouton.addEventListener("click", () => { montrer(p.role); fermerMenu(); });
      nav.append(bouton);
    }
    for (const b of BIENTOT) {
      const bouton = document.createElement("button");
      bouton.type = "button";
      bouton.textContent = `${b.titre} · bientôt`;
      bouton.dataset.bientot = "";
      bouton.disabled = true;
      nav.append(bouton);
    }
  }
}

function boutonsDeRole() {
  return [...$("onglets").children, ...$("tiroir-roles").children];
}

function ouvrirMenu() {
  document.body.classList.add("tiroir-ouvert");
  $("tiroir").setAttribute("aria-hidden", "false");
}
function fermerMenu() {
  document.body.classList.remove("tiroir-ouvert");
  $("tiroir").setAttribute("aria-hidden", "true");
}

function montrer(role) {
  if (robot.visible === role) return;
  const ancien = PANNEAUX.find((p) => p.role === robot.visible);
  if (ancien && ancien.cacher) ancien.cacher();
  robot.visible = role;
  for (const section of document.querySelectorAll("[data-panneau]")) {
    section.hidden = section.dataset.panneau !== role;
  }
  for (const bouton of boutonsDeRole()) {
    bouton.setAttribute("aria-pressed", String(bouton.dataset.role === role));
  }
  deplacerJournal(document.querySelector(`[data-panneau="${role}"] .colonne`));
  document.body.classList.toggle("manuel-visible", role === "manuel");
  try { localStorage.setItem("argos-panneau", role); } catch { /* stockage bloqué : sans importance */ }
  const nouveau = PANNEAUX.find((p) => p.role === role);
  if (nouveau && nouveau.montrer) nouveau.montrer();
}

// ===== Démarrage ================================================================
function demarrer() {
  demarrerRobot();
  demarrerCommandes();
  demarrerJournal();
  demarrerSante($("sante"), $("bandeau-liaison"));
  clavier.demarrer();

  robot.ecouter("connexion", surConnexion);
  robot.ecouter("deconnexion", surDeconnexion);
  robot.ecouter("etat", surEtat);
  // Robot de nouveau entendu (premier contact, retour après silence ou page
  // cachée) : on redemande tout, son état a pu changer entre-temps.
  robot.ecouter("vivant", (vivant) => {
    if (!vivant) actualise = false;
    else if (!actualise) actualiser();
  });

  brancherAlimentation();
  // Menu : ouvert par ☰, fermé par la croix, à côté, ou Échap.
  document.addEventListener("ouvrir-menu", ouvrirMenu);
  document.addEventListener("montrer-panneau", (e) => montrer(e.detail));
  document.addEventListener("echap", () => {
    fermerMenu(); ouvrirSante(false); ouvrirAlimentation(false);
  });
  $("btn-menu-entete").addEventListener("click", ouvrirMenu);
  $("btn-fermer-tiroir").addEventListener("click", fermerMenu);
  $("fond-tiroir").addEventListener("click", fermerMenu);

  construireOnglets();
  for (const p of PANNEAUX) {
    p.initialiser(robot, document.querySelector(`[data-panneau="${p.role}"]`));
  }

  // Panneau demandé dans l'adresse (ex. http://argos-pi.local:8080/#manuel),
  // sinon le dernier ouvert, sinon Service.
  let premier = location.hash.slice(1);
  if (!PANNEAUX.some((p) => p.role === premier)) {
    try { premier = localStorage.getItem("argos-panneau"); } catch { /* idem */ }
  }
  if (!PANNEAUX.some((p) => p.role === premier)) premier = "service";
  montrer(premier);
  afficherEtiquette("…", null);

  robot.noter("Connexion au robot...");
  liaison.demarrer();
}

// ===== Menu ⏻ : veille (ou réveil), redémarrer, éteindre =========================
// « Veille » arrête aussi la tâche en cours. Redémarrer et éteindre demandent
// confirmation : le robot ne répond plus pendant un moment (ou jusqu'au rallumage).
function ouvrirAlimentation(ouvrir) {
  $("menu-alimentation").hidden = !ouvrir;
  $("btn-alimentation").setAttribute("aria-expanded", String(ouvrir));
}

function majVeille() {
  for (const id of ["btn-veille", "btn-veille-tiroir"]) {
    $(id).textContent = robot.etat.mode === "VEILLE" ? "Réveiller" : "Veille";
  }
}

// Ferme le menu ⏻ et le menu ☰ (téléphone) avant d'agir.
function fermerMenus() { ouvrirAlimentation(false); fermerMenu(); }

function brancherAlimentation() {
  $("btn-alimentation").addEventListener("click", () => ouvrirAlimentation($("menu-alimentation").hidden));
  document.addEventListener("click", (e) => {
    if (!$("menu-alimentation").contains(e.target) && !$("btn-alimentation").contains(e.target)) {
      ouvrirAlimentation(false);
    }
  });
  robot.ecouter("etat", majVeille);
  for (const id of ["btn-veille", "btn-veille-tiroir"]) {
    brancher($(id), () => {
      fermerMenus();
      return robot.etat.mode === "VEILLE" ? "reveiller" : "veille";
    });
  }
  for (const id of ["btn-redemarrer-robot", "btn-redemarrer-tiroir"]) {
    brancher($(id), async () => {
      fermerMenus();
      return (await confirmer({ titre: "Redémarrer le robot ?", bouton: "Redémarrer", danger: true,
        texte: "Il ne répond plus pendant environ 1 min ; il faudra ensuite le replacer sur la carte." }))
        && "redemarrer";
    });
  }
  for (const id of ["btn-eteindre", "btn-eteindre-tiroir"]) {
    brancher($(id), async () => {
      fermerMenus();
      return (await confirmer({ titre: "Éteindre le robot ?", bouton: "Éteindre", danger: true,
        texte: "Attendre 10 s, puis couper la batterie. Pour le rallumer : remettre la batterie." }))
        && "eteindre";
    });
  }
}

demarrer();
