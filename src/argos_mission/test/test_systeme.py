"""Tests de systeme.py : redémarrer ou éteindre, sans rien redémarrer pour de vrai."""
import types

from argos_mission import systeme


def test_sans_service_refuse(monkeypatch):
    monkeypatch.setattr(systeme, 'disponible', lambda: False)
    assert 'service' in systeme.programmer('eteindre')


def test_ordre_programme_par_systemd_run(monkeypatch):
    vu = []
    monkeypatch.setattr(systeme, 'disponible', lambda: True)
    monkeypatch.setattr(systeme.subprocess, 'run',
                        lambda commande, **_: vu.append(commande) or types.SimpleNamespace(
                            returncode=0, stderr=''))
    assert systeme.programmer('redemarrer') is None
    assert vu == [['sudo', '-n', 'systemd-run', '--on-active=2',
                   'systemctl', 'restart', 'argos']]


def test_ordre_refuse_par_le_systeme(monkeypatch):
    monkeypatch.setattr(systeme, 'disponible', lambda: True)
    monkeypatch.setattr(systeme.subprocess, 'run',
                        lambda commande, **_: types.SimpleNamespace(
                            returncode=1, stderr='sudo: a password is required'))
    assert 'password' in systeme.programmer('eteindre')
