// noyau/textes.js : les phrases montrées à l'utilisateur (non-spécialiste).
// Commandes du répartiteur et états du robot, traduits en français courant.

export const lisible = (nom) => (nom || "").replace(/_/g, " ");

// Commande → ce que l'utilisateur a demandé (titre du toast).
export function commandeEnClair(texte) {
  const [mot, ...args] = texte.trim().split(/\s+/);
  const nom = lisible(args[0]);
  switch (mot) {
    case "appel": return `Aller à ${nom}`;
    case "patrouille": return "Lancer la patrouille";
    case "base": return "Retour à la base";
    case "repos": return "Repos";
    case "veille": return "Veille";
    case "reveiller": return "Réveiller";
    case "redemarrer": return "Redémarrer le robot";
    case "eteindre": return "Éteindre le robot";
    case "manuel": return args[0] === "lidar" ? "Conduite avec LiDAR"
      : args[0] === "libre" ? "Conduite libre" : "Prendre les commandes";
    case "aligner": return "Aligner le corps sur la tête";
    case "suivre": return "Suis-moi";
    case "choisir": return `Suivre la personne ${args[0]}`;
    case "ajouter": return `Enregistrer le point ${nom}`;
    case "supprimer": return `Supprimer le point ${nom}`;
    case "definir_patrouille": return "Modifier la patrouille";
    case "carte": return `Charger la carte ${nom}`;
    case "redemarrer_navigation": return "Redémarrer la navigation";
    case "cartographier": return "Commencer une nouvelle carte";
    case "completer": return "Compléter la carte";
    case "enregistrer": return nom ? `Enregistrer la carte ${nom}` : "Enregistrer la carte complétée";
    case "abandonner": return "Abandonner la cartographie";
    case "placer": return "Placer le robot";
    case "actualiser": return "Actualiser";
    default: return texte;
  }
}

// Commande acceptée sans message du robot → ce qui se passe maintenant.
export function succesEnClair(texte) {
  const [mot, ...args] = texte.trim().split(/\s+/);
  const nom = lisible(args[0]);
  switch (mot) {
    case "appel": return `Le robot part vers ${nom}.`;
    case "base": return "Le robot rentre à la base.";
    case "patrouille": return "Patrouille lancée.";
    case "repos": return "Le robot est au repos.";
    case "veille": return "Le robot est en veille.";
    case "reveiller": return "Le robot est réveillé.";
    case "manuel": return args[0] === "lidar" ? "Avec LiDAR : le robot ralentit devant les murs."
      : args[0] === "libre" ? "Conduite libre : rien ne retient le robot." : "Le robot obéit maintenant à la page.";
    case "suivre": return "Choisissez la personne à suivre.";
    case "choisir": return "Le robot suit la personne choisie.";
    case "cartographier": return "Promenez le robot pour dessiner la carte.";
    case "completer": return "Promenez le robot dans les zones à ajouter.";
    default: return "Fait.";
  }
}

// État du robot (/argos/etat) → phrase.
export function etatEnClair(mode, cible) {
  const nom = lisible(cible);
  switch (mode) {
    case "REPOS": return "Le robot est au repos, prêt.";
    case "VEILLE": return "Veille : LiDAR et navigation en pause. Toute commande réveille le robot (environ 5 s).";
    case "APPEL": return `Le robot se rend à ${nom}.`;
    case "PATROUILLE": return `Patrouille : en route vers ${nom}.`;
    case "ECHEC": return `Le robot n'a pas pu atteindre ${nom}. Il attend une commande.`;
    case "CARTOGRAPHIE": return cible
      ? `Complément de la carte ${nom} : promenez le robot dans les zones à ajouter.`
      : "Cartographie : promenez le robot pour dessiner la carte.";
    case "MANUEL": return cible === "lidar"
      ? "Commandes prises, avec LiDAR : le robot ralentit puis s'arrête devant un mur."
      : "Commandes prises : le robot obéit à la page.";
    case "SUIVI": return cible === "choix" ? "Suivi : à l'arrêt tant que la personne n'est pas choisie."
      : "Suivi : le robot suit la personne choisie.";
    default: return `État : ${[mode, cible].filter(Boolean).join(" ")}`;
  }
}
