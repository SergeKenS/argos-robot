// outils/tete.js : la tête du robot, commandée depuis Manuel et depuis Service.
// La tête est indépendante des roues : elle se commande dans tous les modes.
//   /argos/tete/vitesse (Vector3) : x = °/s vers la gauche, y = °/s vers le haut.
//       Répété toutes les 100 ms tant qu'on tient ; sans message pendant 0,3 s,
//       le robot arrête la tête de lui-même.
//   /argos/tete/viser (Vector3) : angles visés en degrés. Recentrer = {0, 0}.
//   /argos/tete/angles (Vector3) : angles annoncés par l'ESP32, lus seulement
//       quand un panneau les affiche (batterie et Wi-Fi économisés).
// La santé du robot dit si l'ESP32 répond : commander une tête muette affiche un
// toast au lieu de ne rien faire en silence. « Recentrer » vérifie que la tête
// est bien revenue au centre.
//
// PiloteTete : croix + joystick + touches I J K L, branchés sur la tête, avec la
// règle de permission du panneau (Manuel ou bloc Caméra de Service).

import { liaison } from "../noyau/liaison.js";
import { Croix } from "./croix.js";
import { Joystick } from "./joystick.js";
import { robot } from "../noyau/robot.js";
import { toasts } from "../ui/toasts.js";

const VITESSE = 60;           // °/s, manette à fond
const PERIODE_ENVOI = 100;    // ms
const PERIODE_ANGLES = 100;   // ms : 10 affichages par seconde suffisent
const DELAI_CENTRE = 2500;    // ms pour revenir au centre (la tête va à 90 °/s au plus)
const TOLERANCE_CENTRE = 2;   // degrés (zone morte des servos : 1°)
const RAPPEL_PANNE = 10000;   // ms entre deux toasts « tête en panne »
const VECTEUR = "geometry_msgs/msg/Vector3";

class Tete {
  constructor() {
    this.direction = { x: 0, y: 0 };   // x droite +, y haut + (croix et joystick)
    this.minuterie = null;
    this.vitesse = liaison.topic("/argos/tete/vitesse", VECTEUR);
    this.viser = liaison.topic("/argos/tete/viser", VECTEUR);
    this.vitesse.annoncer();
    this.viser.annoncer();
    this.angles = liaison.topic("/argos/tete/angles", VECTEUR, { throttle_rate: PERIODE_ANGLES });
    this.afficher = null;              // fonction du panneau qui affiche les angles
    this.arreterAffichage = null;
    this.derniersAngles = null;
    this.heurePanne = 0;
    liaison.ecouter("deconnexion", () => this.arreter());
  }

  // Panne connue (santé du robot) : texte à montrer, sinon null.
  panne() {
    if (!robot.vivant || !robot.sante) return null;
    if (robot.sante.tete === "muette") return "L'ESP32 de la tête ne répond plus : vérifier son câble USB.";
    if (robot.sante.tete === "absente") return "Le programme de la tête ne tourne pas sur le robot.";
    return null;
  }
  signalerPanne() {
    const panne = this.panne();
    if (panne && Date.now() - this.heurePanne > RAPPEL_PANNE) {
      this.heurePanne = Date.now();
      toasts.afficher("erreur", "Tête", panne);
    }
    return panne;
  }

  // Direction tenue {x, y} entre -1 et 1 : envoyée tout de suite, puis répétée
  // tant qu'elle n'est pas nulle ; au relâchement, un « 0 » arrête la tête aussitôt.
  piloter(direction) {
    this.direction = direction;
    const tenue = direction.x || direction.y;
    if (tenue) this.signalerPanne();
    this.envoyer();
    if (tenue && !this.minuterie) this.minuterie = setInterval(() => this.envoyer(), PERIODE_ENVOI);
    if (!tenue && this.minuterie) { clearInterval(this.minuterie); this.minuterie = null; }
  }
  envoyer() {
    const { x, y } = this.direction;
    this.vitesse.publier({ x: -x * VITESSE, y: y * VITESSE, z: 0 });
  }
  arreter() {
    if (this.direction.x || this.direction.y || this.minuterie) this.piloter({ x: 0, y: 0 });
  }

  // Recentre la tête et vérifie qu'elle y arrive (angles annoncés par l'ESP32).
  recentrer() {
    const titre = "Recentrer la tête";
    if (!robot.connecte) { toasts.afficher("erreur", titre, "Pas de liaison avec le robot."); return; }
    const panne = this.panne();
    if (panne) { toasts.afficher("erreur", titre, panne); return; }
    this.arreter();
    this.viser.publier({ x: 0, y: 0, z: 0 });
    const toast = toasts.afficher("en-cours", titre, "Envoyé…");
    let fini = false;
    const verifier = (angles) => {
      if (fini || Math.abs(angles.x) > TOLERANCE_CENTRE || Math.abs(angles.y) > TOLERANCE_CENTRE) return;
      fini = true;
      toast.changer("ok", titre, "La tête regarde droit devant.");
      arreterEcoute();
    };
    const arreterEcoute = this.angles.ecouter(verifier);
    setTimeout(() => {
      if (fini) return;
      fini = true;
      arreterEcoute();
      const a = this.derniersAngles;
      toast.changer("erreur", titre, a
        ? `La tête n'est pas revenue au centre (${Math.round(a.x)}°, ${Math.round(a.y)}°).`
        : "Aucune position reçue de la tête.");
    }, DELAI_CENTRE);
  }

  // Angles actuels : afficher({x, y}) reçoit les angles en degrés, ou null quand
  // on cesse d'écouter. Un seul panneau à la fois.
  suivreAngles(afficher) {
    if (afficher === this.afficher) return;
    if (this.arreterAffichage) { this.arreterAffichage(); this.arreterAffichage = null; }
    this.afficher = afficher;
    if (afficher) {
      this.arreterAffichage = this.angles.ecouter((m) => {
        this.derniersAngles = m;
        if (this.afficher) this.afficher(m);
      });
    }
  }
}

// Une seule tête pour toute la page.
let tete = null;
export function teteDuRobot() {
  return (tete ||= new Tete());
}

// Croix (souris, touches I J K L) et joystick (écran tactile) branchés sur la tête.
// permis() : le panneau autorise-t-il à tourner la tête en ce moment ?
// Un relâchement passe toujours, pour que la tête s'arrête.
const TOUCHES_TETE = { KeyI: "haut", KeyK: "bas", KeyJ: "gauche", KeyL: "droite" };

export class PiloteTete {
  // elementCroix, elementJoystick : les éléments de la page ; permis() : voir plus haut.
  constructor({ elementCroix, elementJoystick, permis }) {
    this.permis = permis;
    this.croix = new Croix(elementCroix, TOUCHES_TETE, (d) => this.piloter(d));
    this.joystick = new Joystick(elementJoystick, (d) => this.piloter(d));
  }
  piloter(direction) {
    if (!(direction.x || direction.y) || this.permis()) teteDuRobot().piloter(direction);
  }
  set actif(oui) { this.croix.actif = this.joystick.actif = oui; }
  touche(code, enfoncee) { return this.croix.touche(code, enfoncee); }
  prend(code) { return Boolean(this.croix.touches[code]); }
  relacher() {
    this.croix.toutRelacher();
    if (this.joystick.doigt !== null) this.joystick.relacher();
    teteDuRobot().arreter();
  }
}

// Texte d'un angle : « 0° », « 12° G », « 5° H »...
export function texteAngle(v, positif, negatif) {
  return Math.abs(v) < 0.5 ? "0°" : `${Math.round(Math.abs(v))}° ${v > 0 ? positif : negatif}`;
}
