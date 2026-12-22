"""Garder la bonne personne : la décision, sans ROS (étape 5 ; repris de
essais/suivi_personne/identite).

Principe :
- toutes les personnes visibles sont suivies, pas seulement la bonne (« pistes ») ;
- chacune a une empreinte par image (nombres qui résument son apparence) ; la bonne et les
  autres ont chacune leur album d'empreintes. Une piste ressemble-t-elle plus à la bonne
  qu'aux autres ? La réponse est accumulée sur plusieurs images ;
- on compare des images prises à la même distance (LiDAR) : de près, la caméra ne voit que
  les jambes, et l'empreinte n'a plus rien à voir avec celle du corps entier ;
- garder la personne qu'on suit des yeux est facile (seuil bas) ; la reprendre après l'avoir
  perdue, ou après un contact, demande une preuve forte (seuil haut) ;
- on n'apprend que sans contact et sans doute, et avec 1 s de retard (quarantaine) : si une
  autre personne prend la place de la bonne dans le même cadre, on s'en aperçoit avant de
  l'avoir apprise. Cette erreur-là ne se rattraperait pas ;
- dans le doute, personne : mieux vaut s'arrêter que suivre quelqu'un d'autre ;
- une seule image qui ressemble nettement plus aux autres qu'à la bonne suffit pour lâcher
  la personne suivie (veto, repris d'OCLReID, Ye et al., RA-L 2024) : une moyenne
  l'effacerait. Sur les scènes enregistrées (identite/juger.py), 0,6 s passées sur une
  mauvaise personne au lieu de 2,9 s. Essayé puis retiré : douter quand la distance saute
  plus vite qu'une personne ne marche (plus d'erreurs sur ces scènes).
"""
import itertools

import numpy as np

APPRENTISSAGE = 2.0     # s au début : la personne désignée est la bonne, on l'apprend
ALBUM = 60              # empreintes gardées par album
NOUVEAU = 0.97          # on ne garde une empreinte que si elle apporte du nouveau
MEMOIRE = 0.6           # s : durée sur laquelle les preuves s'accumulent
SURSIS = 1.0            # s pour prouver que c'est encore elle, après un contact ou un doute
PROCHE = 0.25           # deux distances sont comparables à 25 % près
RECUL = 0.5             # s : l'apparence est comparée à celle d'il y a une demi-seconde
QUARANTAINE = 1.0       # s entre une image et son entrée dans l'album
OUBLI = 0.5             # s sans être vue : la piste est fermée
ACCROCHE = 0.3          # recouvrement minimal entre deux images pour la même piste
EXAMEN = 2.5            # s : au-delà, une personne non reconnue n'est plus examinée
CONTACT = 0.05          # recouvrement à partir duquel deux personnes se mélangent
VETO = 0.05             # la piste suivie ressemble plus aux autres qu'à la bonne de tant


def recouvrement(a, b):
    """Part commune de deux cadres (x1, y1, x2, y2), de 0 à 1."""
    x = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    y = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    aire = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - x * y
    return x * y / aire if aire > 0 else 0.0


class Album:
    """Empreintes d'une personne (vecteurs de longueur 1), avec la distance de prise."""

    def __init__(self):
        self.pages, self.distances = [], []

    def apprendre(self, e, d):
        if self.pages and max(np.dot(p, e) for p in self.pages) >= NOUVEAU:
            return
        self.pages.append(e)
        self.distances.append(d or 0.0)
        if len(self.pages) > ALBUM:             # la plus banale laisse sa place
            m = np.array(self.pages)
            proches = (m @ m.T - 2 * np.eye(len(m))).max(axis=1)
            # les premières, apprises quand on était sûr, sont gardées
            i = 10 + int(np.argmax(proches[10:]))
            self.pages.pop(i)
            self.distances.pop(i)

    def ressemblance(self, e, d):
        """(moyenne des 3 pages les plus proches, comparables ?), ou None si l'album est vide.

        Comparables : au moins 3 pages prises à la même distance ; on ne garde qu'elles.
        """
        if not self.pages:
            return None
        notes = np.array(self.pages) @ e
        pareil = np.abs(np.array(self.distances) / (d or 1e9) - 1) < PROCHE
        comparables = pareil.sum() >= 3
        return float(np.mean(np.sort(notes[pareil] if comparables else notes)[-3:])), comparables


NUMEROS = itertools.count(1)   # chaque piste a son numéro, montré par la page au choix


class Piste:
    """Une personne vue d'image en image, avec ses preuves d'être (ou non) la bonne."""

    def __init__(self, t, vu):
        self.numero = next(NUMEROS)
        self.vue, self.cadre = t, vu[0]
        self.passe = []                         # (heure, empreinte) de la dernière demi-seconde
        self.attente = []                       # en quarantaine : (heure, empreinte, distance)
        self.preuve, self.poids = 0.0, 0.0      # moyenne glissante des preuves
        self.examinee = 0.0                     # s passées à la regarder pour la reconnaître
        self.doute = t                          # depuis quand il faut prouver (None : sûr)
        self.notes = (None, None)               # dernières ressemblances : (bonne, autres)

    def douter(self, t):
        if self.doute is None:
            self.doute = t
        self.attente = []

    def rupture(self, t, e):
        """Ressemblance avec la même piste il y a une demi-seconde."""
        self.passe = [q for q in self.passe if t - q[0] <= RECUL + 0.05] + [(t, e)]
        return float(np.dot(self.passe[0][1], e))

    def ajouter(self, dt, preuve):
        self.poids = np.exp(-dt / MEMOIRE) * self.poids + 1
        self.preuve += (preuve - self.preuve) / self.poids


class BonnePersonne:
    """Parmi les personnes vues, laquelle est celle qu'on suit (ou aucune)."""

    def __init__(self, garder, reprendre, marge, rupture, images_sures=4):
        """Réglages propres à l'empreinte choisie.

        garder, reprendre : ressemblance exigée pour continuer, et pour (re)commencer ;
        marge : écart exigé entre « la bonne » et « une autre » ;
        rupture : ressemblance à une demi-seconde d'écart, en dessous de laquelle on doute ;
        images_sures : images nécessaires avant d'affirmer.
        """
        self.garder, self.reprendre, self.marge = garder, reprendre, marge
        self.rupture, self.images_sures = rupture, images_sures
        self.bonne, self.autres = Album(), Album()
        self.pistes, self.choisie, self.visibles = [], None, []
        self.debut = self.avant = None

    def choisir(self, t, vus, designee=None):
        """Numéro de la bonne personne dans « vus » (cadre, empreinte, distance), ou None.

        designee : son numéro au démarrage, donné par la commande « suis-moi ».
        """
        dt = 0.1 if self.avant is None else max(0.01, t - self.avant)
        self.avant = t
        piste_de = self.visibles = self.accrocher(t, vus)
        seul = [all(recouvrement(v[0], w[0]) < CONTACT for j, w in enumerate(vus) if j != i)
                for i, v in enumerate(vus)]
        if designee is not None and self.debut is None:
            self.designer(t, piste_de[designee])
        if self.debut is None:
            return None
        if t - self.debut < APPRENTISSAGE:
            for p, v, s in zip(piste_de, vus, seul):
                if s:
                    (self.bonne if p is self.choisie else self.autres).apprendre(*v[1:])
        else:
            for p, v, s in zip(piste_de, vus, seul):
                if not s:
                    p.douter(t)
                preuve = self.juger(p, *v[1:])
                p.ajouter(dt, preuve)
                if p is self.choisie and self.contredite(p):
                    # Veto : cette image compte entière. Sans doute ni sursis : si elle était
                    # sûre, la piste est lâchée tout de suite (decider) et devra être reprise.
                    p.preuve = min(p.preuve, preuve)
            self.decider(t)
            for p, v, s in zip(piste_de, vus, seul):
                self.etudier(t, p, v, s)
        return next((i for i, p in enumerate(piste_de) if p is self.choisie), None)

    def designer(self, t, piste):
        """La personne choisie (sur la page) : la bonne, apprise à partir de maintenant."""
        self.debut, self.choisie = t, piste
        piste.doute = None

    @property
    def sure(self):
        """Faux pendant un doute : regarder la personne, mais ne pas avancer vers elle."""
        return self.choisie is not None and self.choisie.doute is None

    def a_examiner(self, duree):
        """Bonne personne introuvable : numéro de celle à regarder pour vérifier, ou None.

        La plus ressemblante, pendant EXAMEN s au plus : ensuite c'est sans doute une autre,
        et la tête reprend sa recherche. duree : temps depuis l'image précédente (s).
        """
        restent = [(p.preuve, i) for i, p in enumerate(self.visibles)
                   if p.poids > 1 and p.examinee < EXAMEN]
        if self.debut is None or self.choisie in self.visibles or not restent:
            return None
        i = max(restent)[1]
        self.visibles[i].examinee += duree
        return i

    def etudier(self, t, piste, vu, seul):
        """Apprend la bonne personne avec retard, et les autres tout de suite."""
        if not (seul and self.sure):
            piste.attente = []
        elif piste is not self.choisie:
            # Vue en même temps que la bonne, à un autre endroit : c'est forcément une autre.
            if self.choisie.vue == t:
                self.autres.apprendre(*vu[1:])
        else:
            piste.attente.append((t, *vu[1:]))
            while t - piste.attente[0][0] >= QUARANTAINE:
                self.bonne.apprendre(*piste.attente.pop(0)[1:])

    def juger(self, piste, e, d):
        """Positif : ressemble à la bonne personne, et plus qu'aux autres."""
        bonne, comparables = self.bonne.ressemblance(e, d) or (0.0, False)
        autre = self.autres.ressemblance(e, d)
        piste.notes = (bonne, None if autre is None else autre[0])     # pour les mesures
        sur = piste is self.choisie and piste.doute is None
        # Jamais vue à cette distance : on ne reproche pas à la bonne personne de changer.
        preuve = bonne - (self.garder if sur else self.reprendre)
        if sur and not comparables:
            preuve = max(preuve, 0.0)
        return preuve if autre is None else min(preuve, bonne - autre[0] - self.marge)

    @staticmethod
    def contredite(piste):
        """Vrai si la dernière image ressemble nettement plus aux autres qu'à la bonne."""
        bonne, autre = piste.notes
        return autre is not None and autre > bonne + VETO

    def decider(self, t):
        c = self.choisie
        if c is not None and c.poids >= self.images_sures:
            if c.doute is not None and c.preuve > 0 and t - c.doute > MEMOIRE / 2:
                c.doute = None                              # prouvé : c'est toujours elle
            # Le sursis protège d'images mélangées ; pas d'une image qui dit « une autre ».
            if c.preuve < 0 and (c.doute is None or t - c.doute > SURSIS
                                 or self.contredite(c)):
                self.choisie = None
        if self.choisie is not None and self.choisie not in self.pistes:
            self.choisie = None
        sures = [p for p in self.pistes if p.preuve > 0 and p.poids >= self.images_sures]
        if sures:
            meilleure = max(sures, key=lambda p: p.preuve)
            # changer de personne demande un net avantage
            if self.choisie is None or meilleure.preuve > self.choisie.preuve + self.marge:
                self.choisie, meilleure.doute = meilleure, None

    def accrocher(self, t, vus):
        """Relie chaque personne vue à une piste (recouvrement des cadres)."""
        self.pistes = [p for p in self.pistes if t - p.vue <= OUBLI]
        paires = sorted(((recouvrement(p.cadre, v[0]), n, i) for n, p in enumerate(self.pistes)
                         for i, v in enumerate(vus)), reverse=True)
        piste_de, prises = [None] * len(vus), set()
        for r, n, i in paires:
            if r >= ACCROCHE and n not in prises and piste_de[i] is None:
                prises.add(n)
                piste_de[i] = self.pistes[n]
        for i, v in enumerate(vus):
            if piste_de[i] is None:
                piste_de[i] = Piste(t, v)
                self.pistes.append(piste_de[i])
            p = piste_de[i]
            if p.rupture(t, v[1]) < self.rupture or t - p.vue > 0.25:
                p.douter(t)                     # changement brusque, ou perdue un instant
            p.vue, p.cadre = t, v[0]
        return piste_de
