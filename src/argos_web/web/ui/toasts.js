// ui/toasts.js : messages éphémères en bas de l'écran (en haut sur téléphone).
// Un toast par commande : il naît « en cours », puis devient « fait », « refusé »
// ou « erreur » quand le robot répond. Les succès s'effacent seuls ; les refus et
// les erreurs restent jusqu'à ce qu'on les ferme (on ne rate pas un problème).
//   const t = toasts.afficher("en-cours", "Aller à couloir", "Envoi…");
//   t.changer("ok", "Aller à couloir", "En route.");
//   t.proposer("Redémarrer la navigation", () => ...)   bouton pour réparer, dans le toast

const DUREE_SUCCES = 4000;     // ms
const DUREE_INFO = 6000;
const MAXIMUM = 4;             // au-delà, les plus anciens succès disparaissent

const SYMBOLES = { "en-cours": "…", ok: "✓", info: "i", refus: "!", erreur: "✕" };

let zone = null;

function preparer() {
  if (zone) return zone;
  zone = document.createElement("div");
  zone.className = "toasts";
  zone.setAttribute("role", "status");
  zone.setAttribute("aria-live", "polite");
  document.body.append(zone);
  return zone;
}

class Toast {
  constructor(statut, titre, texte) {
    this.element = document.createElement("div");
    this.element.className = "toast";
    this.symbole = document.createElement("span");
    this.symbole.className = "symbole";
    this.symbole.setAttribute("aria-hidden", "true");
    const corps = document.createElement("div");
    corps.className = "corps";
    this.titre = document.createElement("strong");
    this.texte = document.createElement("span");
    this.bouton = document.createElement("button");
    this.bouton.type = "button";
    this.bouton.className = "petit principal action";
    this.bouton.hidden = true;
    this.bouton.addEventListener("click", () => { const faire = this.faire; this.fermer(); if (faire) faire(); });
    corps.append(this.titre, this.texte, this.bouton);
    const fermer = document.createElement("button");
    fermer.type = "button";
    fermer.className = "fermer";
    fermer.setAttribute("aria-label", "Fermer ce message");
    fermer.textContent = "✕";
    fermer.addEventListener("click", () => this.fermer());
    this.element.append(this.symbole, corps, fermer);
    this.minuterie = null;
    preparer().append(this.element);
    this.changer(statut, titre, texte);
    limiter();
  }

  // statut : « en-cours », « ok », « info », « refus » ou « erreur ».
  changer(statut, titre, texte = "") {
    if (!this.element.isConnected) preparer().append(this.element);   // réponse tardive
    this.statut = statut;
    this.element.dataset.statut = statut;
    this.symbole.textContent = SYMBOLES[statut] || "";
    this.titre.textContent = titre;
    this.texte.textContent = texte;
    this.texte.hidden = !texte;
    this.bouton.hidden = true;           // une proposition ne survit pas à un changement
    clearTimeout(this.minuterie);
    const duree = statut === "ok" ? DUREE_SUCCES : statut === "info" ? DUREE_INFO : 0;
    if (duree) this.minuterie = setTimeout(() => this.fermer(), duree);
    return this;
  }

  // Bouton qui répare la cause du problème (ex. « Redémarrer la navigation »).
  proposer(libelle, faire) {
    this.faire = faire;
    this.bouton.textContent = libelle;
    this.bouton.hidden = false;
    return this;
  }

  fermer() {
    clearTimeout(this.minuterie);
    this.element.remove();
  }
}

// Trop de toasts : on retire les plus anciens qui ne signalent pas un problème.
function limiter() {
  const tous = [...zone.children];
  for (const element of tous) {
    if (zone.children.length <= MAXIMUM) break;
    if (!["refus", "erreur"].includes(element.dataset.statut)) element.remove();
  }
}

export const toasts = {
  afficher(statut, titre, texte = "") { return new Toast(statut, titre, texte); },
  // Pour les tests et le débogage : textes affichés en ce moment.
  visibles() { return zone ? [...zone.children].map((e) => e.textContent) : []; },
};
