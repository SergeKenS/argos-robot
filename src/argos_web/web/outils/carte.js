// outils/carte.js : dessine la carte du bâtiment, les points et le robot.
// Utilisée par les panneaux Service et Cartographie (une instance par canvas).
// Fonctions en option : choisir un emplacement et sa direction (appuyer à
// l'endroit, glisser vers où le robot regardera, relâcher), placer le robot (même
// geste : là où il est, vers où il regarde), montrer les obstacles que Nav2 a vus
// en plus de la carte (avecObstacles). Même geste que « 2D Goal Pose » de RViz.

// Contour du robot en mètres, depuis le milieu de l'axe des roues (footprint de
// config/nav2_robot.yaml) : dessiné à sa vraie taille.
const CONTOUR = { avant: 0.19, arriere: 0.08, demiLargeur: 0.0725 };

function couleur(nom) {
  return getComputedStyle(document.documentElement).getPropertyValue(nom).trim();
}
function rgb(hex) {
  const n = parseInt(hex.slice(1), 16);
  return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
}

export class Carte {
  // canvas : l'élément <canvas> ; message : texte affiché tant que la carte n'est pas arrivée.
  // avecPoints : dessiner les points nommés ; surSelection(point) : appelée après le
  // geste de choix, point = {x, y, t (radians), oriente (faux : simple appui, t = 0)}.
  // avecObstacles : montrer les obstacles vus par le LiDAR et gardés par Nav2 (demandés
  // au robot seulement tant que cette carte est à l'écran).
  constructor(canvas, robot, { message = null, avecPoints = true, surSelection = null,
    avecObstacles = false } = {}) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.robot = robot;
    this.message = message;
    this.avecPoints = avecPoints;
    this.surSelection = surSelection;
    this.selection = null;       // emplacement choisi {x, y, t, oriente}, mètres et radians
    this.choix = null;           // choix en cours {depart, fin}
    this.placement = null;       // placement en cours {depart, fin, fini}
    this.image = null;           // carte déjà convertie en image
    this.source = null;          // message /map d'où vient l'image
    this.prevu = false;
    this.avecObstacles = avecObstacles;
    this.imageObstacles = null;  // obstacles déjà convertis en image
    this.sourceObstacles = null; // message d'où vient cette image
    this.suit = false;           // obstacles demandés au robot

    for (const evenement of ["carte", "pose", "points", "etat", "obstacles"]) {
      robot.ecouter(evenement, () => this.dessiner());
    }
    // Le canvas suit la taille de son cadre (et la densité de pixels de l'écran).
    // Taille nulle = panneau caché : on cesse de demander les obstacles.
    new ResizeObserver(() => {
      const dpr = window.devicePixelRatio || 1;
      canvas.width = Math.round(canvas.clientWidth * dpr);
      canvas.height = Math.round(canvas.clientHeight * dpr);
      const visible = canvas.width > 0;
      if (this.avecObstacles && visible !== this.suit) {
        this.suit = visible;
        robot.suivreObstacles(visible);
      }
      this.dessiner();
    }).observe(canvas);

    canvas.addEventListener("pointerdown", (e) => this.appuyer(e));
    canvas.addEventListener("pointermove", (e) => this.glisser(e));
    canvas.addEventListener("pointerup", () => this.relacher());
    canvas.addEventListener("pointercancel", () => { this.choix = null; this.dessiner(); });
    // Sur écran tactile, glisser sur la carte choisit une direction : pas de défilement.
    this.toucherNormal = surSelection ? "none" : "";
    canvas.style.touchAction = this.toucherNormal;
  }

  // ----- Placement du robot (équivalent de « 2D Pose Estimate » de RViz) -----
  // fini(x, y, t) est appelée au relâchement ; t = angle en radians.
  commencerPlacement(fini) {
    this.placement = { depart: null, fin: null, fini };
    this.canvas.style.touchAction = "none";   // pas de défilement pendant le geste
    this.dessiner();
  }
  annulerPlacement() {
    this.placement = null;
    this.canvas.style.touchAction = this.toucherNormal;
    this.dessiner();
  }

  oublierSelection() { this.selection = null; this.dessiner(); }

  // ----- Conversions mètres <-> pixels -----
  vue() {
    const { width: l, height: h, resolution: r, origin } = this.robot.carte.info;
    const echelle = Math.min(this.canvas.width / l, this.canvas.height / h);   // pixels par cellule
    return {
      echelle, r, h, ox: origin.position.x, oy: origin.position.y,
      dx: (this.canvas.width - l * echelle) / 2, dy: (this.canvas.height - h * echelle) / 2,
    };
  }
  versEcran(v, x, y) {
    return [v.dx + ((x - v.ox) / v.r) * v.echelle, v.dy + (v.h - (y - v.oy) / v.r) * v.echelle];
  }
  // Position du pointeur sur la carte, en mètres (null hors de la carte).
  pointeur(e) {
    if (!this.robot.carte) return null;
    const dpr = window.devicePixelRatio || 1;
    const rect = this.canvas.getBoundingClientRect();
    const v = this.vue();
    const px = (e.clientX - rect.left) * dpr, py = (e.clientY - rect.top) * dpr;
    const x = v.ox + ((px - v.dx) / v.echelle) * v.r;
    const y = v.oy + (v.h - (py - v.dy) / v.echelle) * v.r;
    const i = this.robot.carte.info;
    if (x < v.ox || x > v.ox + i.width * i.resolution || y < v.oy || y > v.oy + i.height * i.resolution) return null;
    return { x, y };
  }

  // ----- Gestes -----
  // Un geste (placement, sinon choix d'un emplacement) : appuyer, glisser, relâcher.
  geste() { return this.placement || this.choix; }
  appuyer(e) {
    if (!this.placement && !this.surSelection) return;
    const p = this.pointeur(e);
    if (!p) return;
    if (this.placement) this.placement.depart = p;
    else this.choix = { depart: p, fin: null };
    this.canvas.setPointerCapture(e.pointerId);   // suivre le geste même hors du canvas
    this.dessiner();
  }
  glisser(e) {
    const geste = this.geste();
    if (!geste || !geste.depart) return;
    geste.fin = this.pointeur(e) || geste.fin;
    this.dessiner();
  }
  relacher() {
    const geste = this.geste();
    if (!geste || !geste.depart) return;
    const { depart, fin } = geste;
    // Orientation = direction du glissé (glissé de moins de 10 cm : pas de direction).
    const glisse = Boolean(fin) && Math.hypot(fin.x - depart.x, fin.y - depart.y) > 0.1;
    const angle = glisse ? Math.atan2(fin.y - depart.y, fin.x - depart.x) : null;
    if (this.placement) {
      // Placement sans direction : on garde l'orientation actuelle du robot.
      const fini = this.placement.fini, pose = this.robot.pose;
      this.annulerPlacement();
      fini(depart.x, depart.y, angle ?? (pose ? pose.t : 0));
      return;
    }
    // Choix sans direction : 0 (vers la droite de la carte), signalé par oriente.
    const arrondi = (v) => Math.round(v * 100) / 100;
    this.choix = null;
    this.selection = { x: arrondi(depart.x), y: arrondi(depart.y), t: arrondi(angle ?? 0), oriente: glisse };
    this.surSelection(this.selection);
    this.dessiner();
  }

  // ----- Dessin -----
  // Regroupe les demandes : au plus une image par rafraîchissement d'écran.
  dessiner() {
    if (this.prevu) return;
    this.prevu = true;
    requestAnimationFrame(() => { this.prevu = false; this.dessinerMaintenant(); });
  }

  // Une cellule = un pixel ; dans le message, la ligne 0 est en BAS de la carte.
  construireImage() {
    const carte = this.robot.carte;
    const { width: l, height: h } = carte.info;
    const image = document.createElement("canvas");
    image.width = l; image.height = h;
    const ic = image.getContext("2d");
    const pixels = ic.createImageData(l, h);
    const libre = rgb(couleur("--carte-libre")), occupe = rgb(couleur("--carte-occupe"));
    const inconnu = rgb(couleur("--carte-inconnu"));
    for (let ligne = 0; ligne < h; ligne++) {
      for (let col = 0; col < l; col++) {
        const valeur = carte.data[ligne * l + col];   // -1 inconnu, 0 libre ... 100 occupé
        const c = valeur < 0 ? inconnu : valeur >= 50 ? occupe : libre;
        const i = ((h - 1 - ligne) * l + col) * 4;
        pixels.data[i] = c[0]; pixels.data[i + 1] = c[1]; pixels.data[i + 2] = c[2]; pixels.data[i + 3] = 255;
      }
    }
    ic.putImageData(pixels, 0, 0);
    return image;
  }

  // Obstacles : cases que Nav2 juge occupées (100) alors que la carte les dit libres
  // ou inconnues ; tout le reste transparent.
  construireObstacles() {
    const nav = this.robot.obstacles, carte = this.robot.carte;
    const { width: l, height: h } = nav.info;
    const memeGrille = carte && carte.info.width === l && carte.info.height === h;
    const image = document.createElement("canvas");
    image.width = l; image.height = h;
    const ic = image.getContext("2d");
    const pixels = ic.createImageData(l, h);
    const c = rgb(couleur("--carte-obstacle"));
    for (let ligne = 0; ligne < h; ligne++) {
      for (let col = 0; col < l; col++) {
        const k = ligne * l + col;
        if (nav.data[k] !== 100 || (memeGrille && carte.data[k] >= 50)) continue;
        const i = ((h - 1 - ligne) * l + col) * 4;
        pixels.data[i] = c[0]; pixels.data[i + 1] = c[1]; pixels.data[i + 2] = c[2]; pixels.data[i + 3] = 255;
      }
    }
    ic.putImageData(pixels, 0, 0);
    return image;
  }

  dessinerMaintenant() {
    const { ctx, canvas, robot } = this;
    if (canvas.width === 0) return;   // panneau caché
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    if (this.message) this.message.hidden = Boolean(robot.carte);
    if (!robot.carte) return;
    if (this.source !== robot.carte) { this.image = this.construireImage(); this.source = robot.carte; }
    const v = this.vue();
    const dpr = window.devicePixelRatio || 1;

    ctx.imageSmoothingEnabled = false;   // garder des cellules nettes
    ctx.drawImage(this.image, v.dx, v.dy, robot.carte.info.width * v.echelle, robot.carte.info.height * v.echelle);

    // Obstacles vus par le LiDAR, par-dessus la carte (leur grille peut différer).
    if (this.avecObstacles && robot.obstacles) {
      if (this.sourceObstacles !== robot.obstacles) {
        this.imageObstacles = this.construireObstacles();
        this.sourceObstacles = robot.obstacles;
      }
      const i = robot.obstacles.info;
      const [x, y] = this.versEcran(v, i.origin.position.x, i.origin.position.y + i.height * i.resolution);
      const k = (i.resolution / v.r) * v.echelle;   // pixels d'écran par case de Nav2
      ctx.drawImage(this.imageObstacles, x, y, i.width * k, i.height * k);
    }

    // Points nommés. En cartographie, ils appartiennent à l'ancienne carte : cachés.
    if (this.avecPoints && robot.etat.mode !== "CARTOGRAPHIE") {
      ctx.font = `600 ${13 * dpr}px Rajdhani, sans-serif`;
      for (const [nom, p] of Object.entries(robot.points)) {
        const [x, y] = this.versEcran(v, p.x, p.y);
        const ordre = robot.patrouille.indexOf(nom);
        const cible = nom === robot.etat.cible;
        const taille = (cible ? 9 : 7) * dpr;
        ctx.beginPath();
        // La base est un carré, les autres points des disques.
        if (nom === "base") ctx.rect(x - taille, y - taille, 2 * taille, 2 * taille);
        else ctx.arc(x, y, taille, 0, 2 * Math.PI);
        ctx.fillStyle = nom === "base" ? couleur("--service") : ordre >= 0 ? couleur("--ok") : couleur("--carte-point");
        ctx.fill();
        if (cible) { ctx.lineWidth = 3 * dpr; ctx.strokeStyle = couleur("--orange"); ctx.stroke(); }
        ctx.fillStyle = couleur("--texte");
        ctx.fillText(ordre >= 0 ? `${ordre + 1}. ${nom}` : nom, x + 11 * dpr, y + 4 * dpr);
      }
    }

    // Emplacement choisi : une croix, et un trait vers où le robot regardera.
    if (this.selection && !this.choix) {
      const [x, y] = this.versEcran(v, this.selection.x, this.selection.y);
      const t = 7 * dpr;
      ctx.strokeStyle = couleur("--carte-selection"); ctx.lineWidth = 2.5 * dpr;
      ctx.beginPath();
      ctx.moveTo(x - t, y - t); ctx.lineTo(x + t, y + t);
      ctx.moveTo(x + t, y - t); ctx.lineTo(x - t, y + t);
      if (this.selection.oriente) {
        const l = 22 * dpr;   // y de l'écran vers le bas : -sin
        ctx.moveTo(x, y); ctx.lineTo(x + l * Math.cos(this.selection.t), y - l * Math.sin(this.selection.t));
      }
      ctx.stroke();
    }

    // Robot : son contour à sa vraie taille (agrandi s'il serait trop petit pour
    // être vu), avec un trait dans le sens de la marche.
    if (robot.pose) {
      const [x, y] = this.versEcran(v, robot.pose.x, robot.pose.y);
      const metre = v.echelle / v.r;                                   // pixels par mètre
      const zoom = Math.max(1, (6 * dpr) / (CONTOUR.demiLargeur * metre));
      const e = metre * zoom;
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(-robot.pose.t);                                       // y de l'écran vers le bas
      ctx.fillStyle = couleur("--orange"); ctx.globalAlpha = 0.85;
      ctx.fillRect(-CONTOUR.arriere * e, -CONTOUR.demiLargeur * e,
        (CONTOUR.avant + CONTOUR.arriere) * e, 2 * CONTOUR.demiLargeur * e);
      ctx.globalAlpha = 1;
      ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(CONTOUR.avant * e * 1.8, 0);
      ctx.strokeStyle = couleur("--orange"); ctx.lineWidth = 3 * dpr; ctx.stroke();
      ctx.restore();
    }

    // Geste en cours : flèche pointillée du point pressé vers le pointeur
    // (orange pour le placement du robot, couleur de sélection pour un emplacement).
    const geste = this.geste();
    if (geste && geste.depart) {
      const teinte = couleur(this.placement ? "--orange" : "--carte-selection");
      const [x1, y1] = this.versEcran(v, geste.depart.x, geste.depart.y);
      const fin = geste.fin || geste.depart;
      const [x2, y2] = this.versEcran(v, fin.x, fin.y);
      ctx.setLineDash([6 * dpr, 4 * dpr]);
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2);
      ctx.strokeStyle = teinte; ctx.lineWidth = 3 * dpr; ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath(); ctx.arc(x1, y1, 6 * dpr, 0, 2 * Math.PI);
      ctx.fillStyle = teinte; ctx.fill();
    }
  }
}
