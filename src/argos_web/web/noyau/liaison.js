// noyau/liaison.js : la connexion avec le robot (rosbridge, port 9090).
// C'est le SEUL fichier de la page qui utilise ROSLIB. Les autres demandent :
//   liaison.topic(nom, type, options) : un topic « durable ». Il survit aux
//     coupures : après une reconnexion, ses abonnements et son annonce sont refaits
//     sans que le panneau ait rien à faire. On ne s'abonne côté robot que tant
//     qu'au moins une fonction écoute (sobriété : rien n'est envoyé pour rien).
//   liaison.service(nom, type, requete) : appel de service, renvoie une promesse.
//   liaison.ecouter("connexion" | "deconnexion", fonction).

const URL_ROSBRIDGE = `ws://${location.hostname || "localhost"}:9090`;
const RECONNEXION = 3000;      // ms entre deux essais
const DELAI_SERVICE = 8000;    // ms : un service qui ne répond pas est en échec

let ros = null;
const topics = new Map();      // nom → TopicDurable
const ecouteurs = { connexion: [], deconnexion: [] };

function emettre(evenement) {
  for (const fonction of ecouteurs[evenement]) {
    try { fonction(); } catch (erreur) { console.error(erreur); }
  }
}

class TopicDurable {
  constructor(nom, type, options) {
    // garderCache : rester abonné quand la page est cachée (messages rares et
    // qu'on ne veut pas manquer : réponses, état, journal). Les autres (odométrie,
    // carte, santé...) se coupent : rien n'est envoyé à un onglet que personne ne regarde.
    const { garderCache = false, ...optionsRos } = options;
    this.nom = nom;
    this.type = type;
    this.options = optionsRos;   // ex. { throttle_rate: 100 }
    this.garderCache = garderCache;
    this.fonctions = new Set();  // qui écoute
    this.annonce = false;        // on publie sur ce topic
    this.ros = null;             // ROSLIB.Topic de la connexion actuelle
    this.rappel = null;          // fonction donnée à ROSLIB (pour s'en désabonner)
  }

  // Appelée à chaque (re)connexion : refait l'annonce et l'abonnement.
  rattacher() {
    // Pas d'option reconnect_on_close: false : dans roslib 1.4.1 elle casse
    // subscribe et advertise (fonction appelée sur le mauvais objet, trouvé par
    // le test de la page). Sans danger ici : chaque reconnexion crée un nouvel objet Ros.
    this.ros = new ROSLIB.Topic({ ros, name: this.nom, messageType: this.type, ...this.options });
    this.rappel = null;
    if (this.annonce) this.ros.advertise();
    this.majAbonnement();
  }
  detacher() { this.ros = null; this.rappel = null; }

  // Abonné si quelqu'un écoute, et si la page est visible (ou garderCache).
  majAbonnement() {
    const voulu = this.fonctions.size > 0 && (this.garderCache || !document.hidden);
    if (!this.ros) return;
    if (voulu && !this.rappel) {
      this.rappel = (message) => {
        for (const fonction of this.fonctions) {
          try { fonction(message); } catch (erreur) { console.error(erreur); }
        }
      };
      this.ros.subscribe(this.rappel);
    } else if (!voulu && this.rappel) {
      // Avec la fonction : roslib 1.4.1 retire alors aussi son écouteur
      // (sans argument, il le garde et les abonnements suivants s'empilent).
      this.ros.unsubscribe(this.rappel);
      this.rappel = null;
    }
  }

  // Écouter : renvoie la fonction qui arrête d'écouter.
  ecouter(fonction) {
    this.fonctions.add(fonction);
    this.majAbonnement();
    return () => {
      this.fonctions.delete(fonction);
      this.majAbonnement();
    };
  }

  // Annoncer sans publier encore : le robot découvre l'éditeur à l'avance et ne
  // perd pas le premier message (découverte ROS 2 pas toujours finie sinon).
  annoncer() {
    if (this.annonce) return;
    this.annonce = true;
    if (this.ros) this.ros.advertise();
  }

  // Publier ; renvoie false si la liaison est coupée (rien n'est parti).
  publier(message) {
    this.annoncer();
    if (!this.ros) return false;
    this.ros.publish(message);
    return true;
  }
}

// Page cachée (onglet en arrière-plan, écran éteint) : flux coupés ; rendus au retour.
document.addEventListener("visibilitychange", () => {
  for (const topic of topics.values()) topic.majAbonnement();
});

function connecter() {
  const nouvelle = new ROSLIB.Ros({ url: URL_ROSBRIDGE });
  nouvelle.on("connection", () => {
    ros = nouvelle;
    for (const topic of topics.values()) topic.rattacher();
    emettre("connexion");
  });
  nouvelle.on("close", () => {
    const etaitConnecte = ros === nouvelle;
    if (etaitConnecte) {
      ros = null;
      for (const topic of topics.values()) topic.detacher();
      emettre("deconnexion");
    }
    setTimeout(connecter, RECONNEXION);
  });
  nouvelle.on("error", () => {});   // « close » suit toujours une erreur
}

export const liaison = {
  get connecte() { return ros !== null; },
  url: URL_ROSBRIDGE,

  demarrer() { connecter(); },

  ecouter(evenement, fonction) { ecouteurs[evenement].push(fonction); },

  // Un même topic demandé à un autre rythme (throttle_rate) = un second objet : le suivi
  // lit le regard vite pendant le choix de la personne, lentement ensuite. Sans options,
  // ou au même rythme, c'est toujours le premier objet.
  topic(nom, type, options = {}) {
    const premier = topics.get(nom);
    const autre = premier && options.throttle_rate !== undefined
      && options.throttle_rate !== premier.options.throttle_rate;
    const cle = autre ? `${nom}@${options.throttle_rate}` : nom;
    if (!topics.has(cle)) {
      const topic = new TopicDurable(nom, type, options);
      topics.set(cle, topic);
      if (ros) topic.rattacher();
    }
    return topics.get(cle);
  },

  // Appel de service ROS. Rejetée si pas de liaison, pas de réponse ou erreur.
  service(nom, type, requete) {
    return new Promise((resoudre, rejeter) => {
      if (!ros) { rejeter(new Error("pas de liaison avec le robot")); return; }
      const minuterie = setTimeout(() => rejeter(new Error("pas de réponse")), DELAI_SERVICE);
      new ROSLIB.Service({ ros, name: nom, serviceType: type }).callService(requete,
        (reponse) => { clearTimeout(minuterie); resoudre(reponse); },
        (erreur) => { clearTimeout(minuterie); rejeter(new Error(String(erreur))); });
    });
  },
};
