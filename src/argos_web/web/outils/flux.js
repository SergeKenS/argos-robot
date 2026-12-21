// outils/flux.js : image de la caméra du robot (flux MJPEG du nœud camera, port 8081).
// La caméra ne s'allume que tant qu'un spectateur est connecté : on ne se branche
// que si quelqu'un regarde, et on coupe dès que ce n'est plus le cas (retirer le
// src de l'image ferme la connexion).
// Utilisé par les panneaux Manuel, Service et Suivi (un seul visible à la fois).

const PORT = 8081;
const RELANCE = 3000;   // ms avant un nouvel essai si l'image n'arrive pas

export class Flux {
  // image : l'élément <img> ; surEtat(etat) reçoit « attente », « direct »,
  // « erreur » ou « arret » pour mettre à jour les messages du panneau.
  constructor(image, surEtat) {
    this.image = image;
    this.surEtat = surEtat;
    this.actif = false;
    this.surveillance = null;
    this.relance = null;
  }

  // Sans effet si le flux tourne déjà : on peut l'appeler à chaque changement d'état.
  demarrer() {
    if (this.actif) return;
    this.actif = true;
    this.connecter();
  }

  connecter() {
    const image = this.image;
    clearTimeout(this.relance);
    image.classList.remove("visible");
    this.surEtat("attente");
    image.onerror = () => {
      image.classList.remove("visible");
      clearInterval(this.surveillance);
      this.surEtat("erreur");
      this.relance = setTimeout(() => this.connecter(), RELANCE);
    };
    // Flux servi par un autre port : demande « CORS », sinon Chrome bloque le flux.
    image.crossOrigin = "anonymous";
    // Le paramètre t évite qu'un ancien flux en cache soit réutilisé.
    image.src = `http://${location.hostname || "localhost"}:${PORT}/flux?t=${Date.now()}`;
    // Un flux MJPEG ne signale pas chaque image : on regarde si une image est arrivée.
    // (L'image reste dans la page, transparente : cachée par « hidden », Chrome ne la décode pas.)
    clearInterval(this.surveillance);
    this.surveillance = setInterval(() => {
      if (image.naturalWidth > 0) {
        clearInterval(this.surveillance);
        image.classList.add("visible");
        this.surEtat("direct");
      }
    }, 300);
  }

  arreter() {
    if (!this.actif) return;
    this.actif = false;
    clearTimeout(this.relance);
    clearInterval(this.surveillance);
    this.image.onerror = null;
    this.image.removeAttribute("src");   // ferme la connexion : la caméra s'éteint
    this.image.classList.remove("visible");
    this.surEtat("arret");
  }
}
