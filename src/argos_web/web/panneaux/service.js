// panneaux/service.js : rôle Service (appel vers un point, patrouille, retour à la base).
// Aussi : placer le robot sur la carte, gérer les points, changer de carte, réglages.
// Commandes envoyées au répartiteur (toutes suivies d'un toast, noyau/commandes.js) :
// appel <point>, patrouille, base, repos, veille, placer x y θ, ajouter, supprimer,
// definir_patrouille, carte <nom>, redemarrer_navigation.
// Bloc Caméra : regarder par les yeux du robot et tourner sa tête pendant qu'il
// roule seul. Rien dans ce bloc ne commande les roues (elles restent à Nav2).

import { Carte } from "../outils/carte.js";
import { Flux } from "../outils/flux.js";
import { teteDuRobot, PiloteTete, texteAngle } from "../outils/tete.js";
import { liaison } from "../noyau/liaison.js";
import { envoyer, brancher, appelerService } from "../noyau/commandes.js";
import { confirmer } from "../ui/dialogue.js";
import { clavier } from "../ui/clavier.js";

const FORMAT_NOM = /^[a-z0-9_]+$/;   // même règle que le répartiteur
const NOEUDS_COSTMAP = ["/global_costmap/global_costmap", "/local_costmap/local_costmap"];
const PARAM_MARGE = "inflation_layer.inflation_radius";
const RAYON_ROBOT = 0.22;            // mètres : la marge ne descend pas en dessous

let robot, carte;
let flux, piloteTete, cameraOuverte = false;
let patrouilleEnAttente = false;     // une modification de la patrouille attend sa réponse
const appelsEnCours = new Set();     // points dont l'appel attend sa réponse (boutons refaits souvent)
const $ = (id) => document.getElementById(id);
const metres = (v) => `${Number(v).toFixed(2).replace(".", ",")} m`;

function initialiser(r) {
  robot = r;
  carte = new Carte($("service-canvas"), robot, {
    message: $("service-message-carte"),
    avecObstacles: true,
    surSelection: (p) => {
      // Direction en degrés, comme une boussole de la carte : 0 = droite, 90 = haut.
      const direction = p.oriente ? `regard ${Math.round(p.t * 180 / Math.PI)}°`
        : "sans direction : glissez pour choisir où le robot regardera";
      $("service-info-selection").textContent = `Emplacement choisi : x ${p.x} · y ${p.y} · ${direction}`;
      majBoutonsAjout();
    },
  });

  // Les boutons des points ne sont refaits qu'au changement d'état ou de points,
  // jamais à chaque position (10 fois/s) : un bouton refait pendant un clic le perdrait.
  robot.ecouter("etat", () => { majEnCours(); afficherPoints(); majCamera(); });
  robot.ecouter("pose", () => { majEnCours(); majBoutonsAjout(); });
  robot.ecouter("points", () => { afficherPoints(); majEnCours(); afficherCartes(); });
  robot.ecouter("carte", majBoutonPlacer);
  robot.ecouter("vivant", (vivant) => { if (vivant) lireMarge(); });
  robot.ecouter("connexion", majCamera);
  robot.ecouter("deconnexion", majCamera);

  // ----- Carte : placer le robot, changer de carte -----
  $("btn-placer").addEventListener("click", basculerPlacement);
  // Demandé par un toast (« Placer le robot ») : panneau Service, mode placement.
  document.addEventListener("placer-robot", () => {
    document.dispatchEvent(new CustomEvent("montrer-panneau", { detail: "service" }));
    if (!carte.placement) basculerPlacement();
    $("service-canvas").scrollIntoView({ behavior: "smooth", block: "center" });
  });
  $("choix-carte").addEventListener("change", majBoutonCarte);
  brancher($("btn-charger-carte"), async () => {
    const nom = $("choix-carte").value;
    if (!nom || nom === robot.carteNom) return null;
    const oui = await confirmer({ titre: `Charger la carte « ${nom} » ?`,
      texte: "Le robot s'arrête et devra être replacé sur la nouvelle carte.", bouton: "Charger" });
    if (!oui) return null;
    carte.oublierSelection();
    return `carte ${nom}`;
  });

  // ----- Mission -----
  brancher($("btn-annuler"), () => "repos");
  brancher($("btn-patrouille"), () => "patrouille");
  brancher($("btn-base"), () => "base");

  // ----- Ajout d'un point -----
  $("nom-point").addEventListener("input", (e) => {
    e.target.value = e.target.value.toLowerCase().replace(/[\s-]/g, "_");
    majBoutonsAjout();
  });
  // Le nom n'est effacé que si le robot a bien enregistré le point.
  const viderNom = (reponse) => {
    if (reponse.statut === "ok") { $("nom-point").value = ""; majBoutonsAjout(); }
  };
  brancher($("btn-ajout-robot"), () => nomValide() && `ajouter ${nomValide()}`, viderNom);
  brancher($("btn-ajout-clic"),
    () => nomValide() && carte.selection
      && `ajouter ${nomValide()} ${carte.selection.x} ${carte.selection.y} ${carte.selection.t}`,
    viderNom);

  // ----- Réglages -----
  $("curseur-marge").addEventListener("input", (e) => { $("valeur-marge").textContent = metres(e.target.value); });
  $("btn-marge").addEventListener("click", appliquerMarge);
  brancher($("btn-redemarrer"), () => "redemarrer_navigation");

  initialiserCamera();
  afficherPoints();
  majEnCours();
  majBoutonPlacer();
  afficherCartes();
}

// ===== Placement du robot ======================================================
// Le robot publie lui-même la position pour AMCL et ne répond « fait » qu'une fois
// qu'AMCL l'a reprise (commande « placer », voir repartiteur.py).
function basculerPlacement() {
  if (carte.placement) {
    carte.annulerPlacement();
    finPlacement();
    return;
  }
  carte.commencerPlacement((x, y, t) => {
    finPlacement("Position envoyée : le robot se recale sur la carte en quelques secondes.");
    envoyer(`placer ${x.toFixed(3)} ${y.toFixed(3)} ${t.toFixed(3)}`);
  });
  $("btn-placer").textContent = "Annuler le placement";
  $("btn-placer").classList.add("orange");
  $("service-info-selection").textContent = "Appuyez là où se trouve le robot, glissez vers où il regarde, relâchez.";
}
function finPlacement(texte = "Pour créer un point : appuyez à l'endroit voulu, glissez vers où le robot regardera, relâchez.") {
  $("btn-placer").textContent = "Placer le robot";
  $("btn-placer").classList.remove("orange");
  $("service-info-selection").textContent = texte;
}
// Placer le robot n'a de sens qu'avec une carte affichée.
function majBoutonPlacer() {
  $("btn-placer").disabled = !robot.carte;
}

// ===== Mission en cours ========================================================
function majEnCours() {
  const { mode, cible } = robot.etat;
  const bloc = $("bloc-en-cours");
  const actif = ["APPEL", "PATROUILLE", "ECHEC"].includes(mode);
  bloc.hidden = !actif;
  if (!actif) return;
  const nom = (cible || "").replace(/_/g, " ");
  bloc.classList.toggle("echec", mode === "ECHEC");
  $("en-cours-titre").textContent = mode === "APPEL" ? `Appel ${nom}`
    : mode === "PATROUILLE" ? `Patrouille · ${nom}` : `Échec · ${nom}`;
  // Distance à vol d'oiseau jusqu'au point visé (le trajet réel est plus long).
  const point = robot.points[cible];
  let surtitre = mode === "ECHEC" ? "EN ATTENTE D'UNE COMMANDE" : "EN ROUTE";
  if (point && robot.pose && mode !== "ECHEC") {
    const d = Math.hypot(point.x - robot.pose.x, point.y - robot.pose.y);
    surtitre += ` · à ${d.toFixed(1).replace(".", ",")} m`;
  }
  $("en-cours-surtitre").textContent = surtitre;
  $("btn-annuler").textContent = "Annuler";
}

// ===== Points ==================================================================
function afficherPoints() {
  const noms = Object.keys(robot.points);

  // Boutons d'appel (la base a son propre bouton).
  const appels = noms.filter((n) => n !== "base").map((nom) => {
    const bouton = document.createElement("button");
    bouton.type = "button";
    bouton.textContent = nom.replace(/_/g, " ");
    if (nom === robot.etat.cible && robot.etat.mode === "APPEL") bouton.dataset.cible = "";
    bouton.dataset.nom = nom;
    // Pas brancher() : la liste est refaite à chaque changement d'état, et un bouton
    // neuf perdrait la marque « occupé ». Elle est gardée ici, par nom de point.
    if (appelsEnCours.has(nom)) marquerOccupe(bouton, true);
    bouton.addEventListener("click", () => appeler(nom));
    return bouton;
  });
  if (appels.length === 0) {
    const vide = document.createElement("p");
    vide.className = "aide";
    vide.textContent = "Aucun point enregistré. Créez-en dans « Points » ci-dessous.";
    appels.push(vide);
  }
  $("points-appel").replaceChildren(...appels);

  // Liste détaillée : patrouille et suppression.
  const lignes = noms.map((nom) => {
    const p = robot.points[nom];
    const li = document.createElement("li");
    const infos = document.createElement("div");
    infos.className = "infos";
    const titre = document.createElement("div");
    titre.className = "nom"; titre.textContent = nom;
    const coord = document.createElement("div");
    coord.className = "coord"; coord.textContent = `x ${p.x} · y ${p.y} · θ ${p.theta}`;
    infos.append(titre, coord);

    // Case « patrouille » : ajoute le point à la fin de la boucle, ou l'en retire.
    // Toutes les cases restent grisées jusqu'à la réponse : deux clics rapides
    // partiraient de la même liste et le second effacerait le premier.
    const label = document.createElement("label");
    const caseP = document.createElement("input");
    caseP.type = "checkbox";
    caseP.checked = robot.patrouille.includes(nom);
    caseP.disabled = patrouilleEnAttente;
    caseP.addEventListener("change", () => modifierPatrouille(nom, caseP.checked));
    label.append(caseP, "Patrouille");

    const supprimer = document.createElement("button");
    supprimer.type = "button";
    supprimer.className = "icone petit discret";
    supprimer.setAttribute("aria-label", `Supprimer le point ${nom}`);
    supprimer.textContent = "✕";
    brancher(supprimer, async () => (await confirmer({
      titre: `Supprimer le point « ${nom} » ?`, bouton: "Supprimer", danger: true,
    })) && `supprimer ${nom}`);

    li.append(infos, label, supprimer);
    return li;
  });
  $("liste-points").replaceChildren(...lignes);
  $("aide-patrouille").hidden = noms.length === 0;

  $("ordre-patrouille").textContent = robot.patrouille.length ? robot.patrouille.join(" > ") : "";
  const sansRonde = robot.patrouille.length === 0, sansBase = !("base" in robot.points);
  $("btn-patrouille").disabled = sansRonde;
  $("btn-base").disabled = sansBase;
  // Boutons grisés : dire pourquoi (pas de survol sur tablette).
  const raisons = [];
  if (sansRonde && noms.length) raisons.push("Patrouille : cochez des points dans « Points ».");
  if (sansBase && noms.length) raisons.push("Retour base : créez un point nommé « base ».");
  $("aide-ronde-base").textContent = raisons.join(" ");
  $("aide-ronde-base").hidden = raisons.length === 0;
}

function marquerOccupe(bouton, oui) {
  if (!bouton) return;
  if (oui) { bouton.dataset.attente = ""; bouton.setAttribute("aria-busy", "true"); }
  else { delete bouton.dataset.attente; bouton.removeAttribute("aria-busy"); }
}
async function appeler(nom) {
  if (appelsEnCours.has(nom)) return;
  const trouver = () => $("points-appel").querySelector(`button[data-nom="${nom}"]`);
  appelsEnCours.add(nom);
  marquerOccupe(trouver(), true);
  try {
    await envoyer(`appel ${nom}`);
  } finally {
    appelsEnCours.delete(nom);
    marquerOccupe(trouver(), false);
  }
}

async function modifierPatrouille(nom, coche) {
  const nouvelle = coche ? [...robot.patrouille, nom] : robot.patrouille.filter((n) => n !== nom);
  patrouilleEnAttente = true;
  for (const c of $("liste-points").querySelectorAll("input[type=checkbox]")) c.disabled = true;
  await envoyer(`definir_patrouille ${nouvelle.join(" ")}`.trim());
  patrouilleEnAttente = false;
  // Refait la liste d'après ce que le robot a gardé (une case refusée se décoche).
  afficherPoints();
}

// Nom du nouveau point : vérifié ici avant l'envoi (le répartiteur revérifie).
function nomValide() {
  const nom = $("nom-point").value.trim();
  const ok = FORMAT_NOM.test(nom);
  $("aide-nom").classList.toggle("erreur", nom !== "" && !ok);
  return ok ? nom : null;
}
function majBoutonsAjout() {
  const nom = nomValide();
  $("btn-ajout-robot").disabled = !nom || !robot.pose;
  $("btn-ajout-clic").disabled = !nom || !carte.selection;
  // Ce qui manque, en une phrase.
  let aide = "";
  if (!nom) aide = "Donnez d'abord un nom au point.";
  else if (nom in robot.points) aide = `« ${nom} » existe déjà : il sera remplacé.`;
  else if (!robot.pose && !carte.selection) aide = "Placez le robot, ou choisissez l'endroit sur la carte (appuyer, glisser, relâcher).";
  $("aide-ajout").textContent = aide;
}

// ===== Cartes disponibles ======================================================
function afficherCartes() {
  const choix = $("choix-carte");
  choix.replaceChildren(...robot.cartes.map((nom) => new Option(nom, nom)));
  choix.value = robot.carteNom;
  choix.hidden = robot.cartes.length < 2;   // une seule carte : rien à choisir
  $("service-titre-carte").textContent = robot.carteNom ? `CARTE : ${robot.carteNom}` : "CARTE";
  majBoutonCarte();
}
function majBoutonCarte() {
  const nom = $("choix-carte").value;
  const autre = Boolean(nom) && nom !== robot.carteNom;
  $("btn-charger-carte").disabled = !autre;
  $("btn-charger-carte").hidden = robot.cartes.length < 2;
  $("btn-charger-carte").textContent = autre ? `Charger « ${nom} »` : "Carte chargée";
}

// ===== Marge de sécurité (paramètre de Nav2 modifié en direct) ==================
// Lecture par le service standard « get_parameters » de chaque nœud ROS 2.
// Silencieuse : Nav2 peut ne pas être encore démarré.
async function lireMarge() {
  try {
    const reponse = await liaison.service(`${NOEUDS_COSTMAP[0]}/get_parameters`,
      "rcl_interfaces/srv/GetParameters", { names: [PARAM_MARGE] });
    const v = reponse.values && reponse.values[0] && reponse.values[0].double_value;
    if (v) { $("curseur-marge").value = v; $("valeur-marge").textContent = metres(v); }
  } catch { /* Nav2 absent : le réglage garde sa valeur */ }
}

// Applique la valeur aux deux cartes de coûts (globale et locale) ; un seul toast.
async function appliquerMarge() {
  const bouton = $("btn-marge");
  if (bouton.dataset.attente !== undefined) return;
  bouton.dataset.attente = "";
  const v = Math.max(RAYON_ROBOT, parseFloat($("curseur-marge").value));
  const titre = `Marge de sécurité ${metres(v)}`;
  const echecs = [];
  let toast = null;
  for (const noeud of NOEUDS_COSTMAP) {
    const appel = await appelerService(titre, `${noeud}/set_parameters`, "rcl_interfaces/srv/SetParameters",
      // type 3 = nombre décimal (rcl_interfaces/msg/ParameterType.PARAMETER_DOUBLE)
      { parameters: [{ name: PARAM_MARGE, value: { type: 3, double_value: v } }] });
    if (toast) appel.toast.fermer(); else toast = appel.toast;
    const r = appel.reponse && appel.reponse.results && appel.reponse.results[0];
    if (!r || !r.successful) echecs.push(`${noeud.split("/")[1]} : ${r ? r.reason || "refusé" : "pas de réponse"}`);
  }
  if (echecs.length) toast.changer("erreur", titre, `Non appliquée (${echecs.join(" ; ")}).`);
  else toast.changer("ok", titre, "Appliquée aux deux cartes de coûts.");
  delete bouton.dataset.attente;
}

// ===== Caméra : regard du robot ================================================
// Le flux et les angles ne tournent que si le bloc est ouvert, ce panneau visible
// et l'onglet affiché. Changer de panneau referme le bloc. En veille, l'image est
// coupée (caméra et Wi-Fi consomment) ; elle revient seule au réveil.
function initialiserCamera() {
  flux = new Flux($("service-video"), afficherFlux);
  piloteTete = new PiloteTete({
    elementCroix: $("service-croix-tete"),
    elementJoystick: $("service-joystick-tete"),
    // Pendant un suivi, la tête appartient au regard (nœud « regard ») : pas à la page.
    permis: () => cameraOuverte && robot.connecte && robot.vivant === true && robot.visible === "service"
      && robot.etat.mode !== "SUIVI",
  });

  $("btn-camera").addEventListener("click", () => ouvrirCamera(!cameraOuverte));
  $("btn-service-recentrer").addEventListener("click", recentrer);

  // Clavier (ui/clavier.js) : I J K L et R, seulement bloc ouvert.
  clavier.enregistrer("service", {
    appuyer(code) {
      if (!cameraOuverte) return false;
      if (code === "KeyR") { recentrer(); return true; }
      return piloteTete.touche(code, true);
    },
    prend: (code) => cameraOuverte && piloteTete.prend(code),
    relacher: (code) => piloteTete.touche(code, false),
    toutRelacher: relacherTete,
  });
  document.addEventListener("visibilitychange", () => { if (robot.visible === "service") majCamera(); });
}

function ouvrirCamera(ouvrir) {
  cameraOuverte = ouvrir;
  $("camera-contenu").hidden = !ouvrir;
  $("camera-aide").hidden = ouvrir;
  $("btn-camera").textContent = ouvrir ? "Fermer" : "Voir l'image";
  $("btn-camera").setAttribute("aria-expanded", String(ouvrir));
  if (!ouvrir) relacherTete();
  majCamera();
}

function majCamera() {
  if (robot.visible !== "service") return;   // l'autre panneau gère la tête
  const enVeille = robot.etat.mode === "VEILLE";
  const regarde = cameraOuverte && robot.connecte && !document.hidden && !enVeille;
  const suivi = robot.etat.mode === "SUIVI";
  piloteTete.actif = regarde && !suivi;
  if (suivi) relacherTete();
  $("service-aide-tete").hidden = !suivi;
  $("btn-service-recentrer").disabled = suivi;
  if (regarde) {
    flux.demarrer();
    teteDuRobot().suivreAngles(afficherAngles);
    return;
  }
  flux.arreter();
  teteDuRobot().suivreAngles(null);
  afficherAngles(null);
  if (cameraOuverte && !robot.connecte) {
    $("service-message-video").textContent = "ROBOT HORS LIGNE";
  } else if (cameraOuverte && enVeille) {
    $("service-message-video").textContent = "ROBOT EN VEILLE · UNE COMMANDE LE RÉVEILLE";
  }
}

// Recentrer : pas pendant un suivi (la tête suit la personne).
function recentrer() {
  if (robot.etat.mode !== "SUIVI") teteDuRobot().recentrer();
}

function relacherTete() {
  if (robot.visible === "service") piloteTete.relacher();
}

function afficherFlux(etat) {
  const message = $("service-message-video"), direct = $("service-en-direct");
  message.hidden = etat === "direct";
  message.textContent = etat === "erreur" ? "IMAGE INDISPONIBLE · NOUVEL ESSAI DANS 3 S"
    : etat === "attente" ? "ALLUMAGE DE LA CAMÉRA…" : "IMAGE DE LA CAMÉRA";
  direct.textContent = etat === "direct" ? "EN DIRECT" : "SANS IMAGE";
  direct.classList.toggle("coupe", etat !== "direct");
}

// Angles de la tête par rapport au corps (degrés) : x = gauche (+), y = haut (+).
function afficherAngles(angles) {
  $("service-tete-lacet").textContent = angles ? texteAngle(angles.x, "gauche", "droite") : "--";
  $("service-tete-tangage").textContent = angles ? texteAngle(angles.y, "haut", "bas") : "--";
}

export default {
  role: "service",
  titre: "Service",
  modes: ["APPEL", "PATROUILLE", "ECHEC"],   // états de /argos/etat qui appartiennent à ce rôle
  initialiser,
  montrer: majCamera,
  cacher() {
    if (carte.placement) { carte.annulerPlacement(); finPlacement(); }
    if (cameraOuverte) ouvrirCamera(false);   // coupe le flux avant de quitter le panneau
  },
};
