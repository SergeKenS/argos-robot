// ui/clavier.js : un seul écouteur clavier pour toute la page.
// Chaque panneau déclare ce qu'il fait des touches ; seul le panneau visible les
// reçoit (avant, deux panneaux écoutaient I J K L en même temps). Rien ne passe
// pendant une saisie de texte ou un dialogue. Un relâchement va à tous les
// panneaux (une touche lâchée arrête toujours ce qu'elle commandait).
//   clavier.enregistrer("manuel", { appuyer(code) → true si prise, relacher(code), toutRelacher() })

import { robot } from "../noyau/robot.js";
import { dialogueOuvert, fermer } from "./dialogue.js";

const panneaux = new Map();

// Saisie de texte en cours : les lettres vont au champ, pas au robot. Une case à
// cocher ou un curseur qui garde le focus ne bloque pas les touches.
const CHAMPS_TEXTE = ["text", "search", "number", "password", "email", "url", "tel"];
function saisieEnCours() {
  const e = document.activeElement;
  if (!e) return false;
  if (e.tagName === "INPUT") return CHAMPS_TEXTE.includes(e.type);
  return ["SELECT", "TEXTAREA"].includes(e.tagName) || e.isContentEditable;
}

function toutRelacher() {
  for (const p of panneaux.values()) p.toutRelacher?.();
}

export const clavier = {
  enregistrer(role, gestionnaire) { panneaux.set(role, gestionnaire); },

  demarrer() {
    document.addEventListener("keydown", (e) => {
      if (dialogueOuvert()) {
        if (e.key === "Escape") fermer(false);
        return;
      }
      if (e.key === "Escape") { document.dispatchEvent(new Event("echap")); return; }
      if (saisieEnCours() || e.ctrlKey || e.metaKey || e.altKey) return;
      const panneau = panneaux.get(robot.visible);
      if (!panneau) return;
      // Touche tenue : le navigateur répète keydown ; seul le premier compte.
      if (e.repeat) { if (panneau.prend?.(e.code)) e.preventDefault(); return; }
      if (panneau.appuyer(e.code)) e.preventDefault();
    });
    document.addEventListener("keyup", (e) => {
      for (const p of panneaux.values()) p.relacher?.(e.code);
    });
    // Fenêtre quittée ou onglet caché : tout ce qui était tenu est relâché.
    window.addEventListener("blur", toutRelacher);
    document.addEventListener("visibilitychange", () => { if (document.hidden) toutRelacher(); });
  },
};
