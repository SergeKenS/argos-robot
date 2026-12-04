"""Tests de processeur.py, avec de faux fichiers /proc/stat et sonde."""
from argos_mission.processeur import Processeur


def ecrire(chemin, texte):
    chemin.write_text(texte)
    return str(chemin)


def test_charge_entre_deux_appels(tmp_path):
    stat = tmp_path / 'stat'
    p = Processeur(stat=ecrire(stat, 'cpu  100 0 100 700 100 0 0 0 0 0\ncpu0 1 2 3\n'))
    assert p.charge() is None                       # premier appel : rien à comparer
    # +1000 au total dont +750 inactif (700 + 50 d'attente du disque) : 25 % occupé.
    ecrire(stat, 'cpu  300 0 150 1400 150 0 0 0 0 0\n')
    assert p.charge() == 25


def test_fichiers_absents_donnent_none(tmp_path):
    p = Processeur(stat=str(tmp_path / 'absent'), sonde=str(tmp_path / 'absente'))
    assert p.charge() is None
    assert p.temperature() is None


def test_temperature_en_degres(tmp_path):
    p = Processeur(sonde=ecrire(tmp_path / 'temp', '57850\n'))
    assert p.temperature() == 58
