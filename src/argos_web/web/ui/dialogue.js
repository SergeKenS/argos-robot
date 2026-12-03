// ui/dialogue.js : confirmation dans la page, à la place de window.confirm.
// window.confirm fige toute la page pendant la question (les ordres répétés de la
// conduite s'arrêtent) et prend l'aspect du navigateur. Ici, rien n'est figé.
//   if (await confirmer({ titre, texte, bouton: "Charger", danger: false })) ...
// Échap ou « Annuler » : false. Entrée sur le bouton : true.

let ouvert = null;   // {element, resoudre} du dialogue affiché

export function confirmer({ titre, texte = "", bouton = "Confirmer", danger = false }) {
  if (ouvert) fermer(false);
  return new Promise((resoudre) => {
    const fond = document.createElement("div");
    fond.className = "dialogue-fond";
    const boite = document.createElement("div");
    boite.className = "dialogue";
    boite.setAttribute("role", "dialog");
    boite.setAttribute("aria-modal", "true");
    const h = document.createElement("h2");
    h.textContent = titre;
    h.id = "dialogue-titre";
    boite.setAttribute("aria-labelledby", h.id);
    const p = document.createElement("p");
    p.textContent = texte;
    p.hidden = !texte;
    const actions = document.createElement("div");
    actions.className = "grille-2";
    const non = document.createElement("button");
    non.type = "button";
    non.className = "discret";
    non.textContent = "Annuler";
    const oui = document.createElement("button");
    oui.type = "button";
    oui.className = danger ? "danger" : "principal";
    oui.textContent = bouton;
    actions.append(non, oui);
    boite.append(h, p, actions);
    fond.append(boite);
    document.body.append(fond);

    ouvert = { element: fond, resoudre };
    non.addEventListener("click", () => fermer(false));
    oui.addEventListener("click", () => fermer(true));
    fond.addEventListener("click", (e) => { if (e.target === fond) fermer(false); });
    oui.focus();
  });
}

export function fermer(reponse = false) {
  if (!ouvert) return;
  const { element, resoudre } = ouvert;
  ouvert = null;
  element.remove();
  resoudre(reponse);
}

export const dialogueOuvert = () => ouvert !== null;
