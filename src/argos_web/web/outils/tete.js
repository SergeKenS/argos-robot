// outils/tete.js : commandes de la tête du robot, partagées par les panneaux
// Manuel et Service. La tête est indépendante des roues : elle se commande dans
// tous les modes (le robot peut rouler seul en Service pendant qu'on regarde).
//   /argos/tete/vitesse (Vector3) : x = °/s vers la gauche, y = °/s vers le haut.
//       Répété toutes les 100 ms tant qu'on tient ; sans message pendant 0,3 s,
//       le robot arrête la tête de lui-même.
//   /argos/tete/viser (Vector3) : angles visés en degrés (x gauche +, y haut +).
//       Recentrer = viser {0, 0}.
//   /argos/tete/angles (Vector3) : angles actuels, lus seulement quand un panneau
//       les affiche (batterie et Wi-Fi économisés).

const VITESSE = 60;          // °/s, manette à fond
const PERIODE_ENVOI = 100;   // ms
const PERIODE_ANGLES = 100;  // ms : 10 affichages par seconde suffisent

class Tete {
  constructor(robot) {
    this.robot = robot;
    this.direction = { x: 0, y: 0 };   // x droite +, y haut + (convention de la croix et du joystick)
    this.minuterie = null;
    this.topicVitesse = this.topicViser = this.topicAngles = null;
    this.afficher = null;              // fonction du panneau qui affiche les angles

    robot.ecouter("connexion", () => { this.creerTopics(); if (this.afficher) this.abonner(); });
    // Liaison perdue : les topics appartiennent à l'ancienne connexion.
    robot.ecouter("deconnexion", () => {
      this.topicVitesse = this.topicViser = this.topicAngles = null;
      this.arreter();
    });
    if (robot.connecte) this.creerTopics();
  }

  creerTopics() {
    this.topicVitesse = this.robot.topic("/argos/tete/vitesse", "geometry_msgs/msg/Vector3");
    this.topicVitesse.advertise();
    this.topicViser = this.robot.topic("/argos/tete/viser", "geometry_msgs/msg/Vector3");
    this.topicViser.advertise();
  }

  // Direction tenue {x, y} entre -1 et 1. Envoyée tout de suite, puis répétée tant
  // qu'elle n'est pas nulle ; au relâchement, un « 0 » arrête la tête sans attendre.
  piloter(direction) {
    this.direction = direction;
    this.envoyer();
    const tenue = direction.x || direction.y;
    if (tenue && !this.minuterie) this.minuterie = setInterval(() => this.envoyer(), PERIODE_ENVOI);
    if (!tenue && this.minuterie) { clearInterval(this.minuterie); this.minuterie = null; }
  }
  envoyer() {
    if (!this.topicVitesse) return;
    const { x, y } = this.direction;
    this.topicVitesse.publish({ x: -x * VITESSE, y: y * VITESSE, z: 0 });
  }
  arreter() {
    if (this.direction.x || this.direction.y || this.minuterie) this.piloter({ x: 0, y: 0 });
  }

  recentrer() {
    if (!this.topicViser) return false;
    this.arreter();
    this.topicViser.publish({ x: 0, y: 0, z: 0 });
    return true;
  }

  // Angles actuels : afficher({x, y}) reçoit les angles en degrés. Un seul panneau
  // à la fois ; suivreAngles(null) se désabonne.
  suivreAngles(afficher) {
    if (afficher === this.afficher) return;
    this.desabonner();
    this.afficher = afficher;
    if (afficher && this.robot.connecte) this.abonner();
  }
  abonner() {
    this.desabonner();
    this.topicAngles = this.robot.topic("/argos/tete/angles", "geometry_msgs/msg/Vector3",
      { throttle_rate: PERIODE_ANGLES });
    this.topicAngles.subscribe((m) => { if (this.afficher) this.afficher(m); });
  }
  desabonner() {
    if (this.topicAngles) { this.topicAngles.unsubscribe(); this.topicAngles = null; }
  }
}

// Une seule tête pour toute la page.
let tete = null;
export function teteDuRobot(robot) {
  return (tete ||= new Tete(robot));
}

// Texte d'un angle : « 0° », « 12° G », « 5° H »...
export function texteAngle(v, positif, negatif) {
  return Math.abs(v) < 0.5 ? "0°" : `${Math.round(Math.abs(v))}° ${v > 0 ? positif : negatif}`;
}
