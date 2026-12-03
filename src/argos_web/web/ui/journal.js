// ui/journal.js : l'historique (journal du robot et changements d'état).
// Les toasts disent ce que devient une commande ; le journal garde la trace de
// tout ce qui s'est passé, y compris ce que le robot a fait seul (arrivée, échec).
// Un seul journal pour la page, déplacé dans la colonne du panneau visible.

import { robot } from "../noyau/robot.js";

const AFFICHES = 10;          // messages visibles sans « Voir plus »

let complet = false;
const $ = (id) => document.getElementById(id);

export function demarrerJournal() {
  document.body.append($("modele-journal").content.cloneNode(true));
  $("btn-journal").addEventListener("click", () => { complet = !complet; afficher(); });
  robot.ecouter("journal", afficher);
  afficher();
}

// Place le journal en bas de la colonne d'un panneau.
export function deplacerJournal(colonne) {
  if (colonne) colonne.append($("bloc-journal"));
}

function afficher() {
  const messages = robot.journal;
  const visibles = complet ? messages : messages.slice(0, AFFICHES);
  $("journal").replaceChildren(...visibles.map(({ heure, texte, niveau }) => {
    const li = document.createElement("li");
    const t = document.createElement("time");
    t.textContent = heure;
    const s = document.createElement("span");
    s.textContent = texte;
    if (niveau !== "info") s.className = niveau;
    li.append(t, s);
    return li;
  }));
  $("journal").classList.toggle("tout", complet);
  const caches = messages.length - AFFICHES;
  $("btn-journal").hidden = caches <= 0;
  $("btn-journal").textContent = complet ? "Voir moins" : `Voir plus (${caches})`;
}
