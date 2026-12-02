# Mesure le processeur pris par différentes façons de diffuser la caméra (20 s chacune).
# Résultats : README.md, « Diffusion de l'image ». Spectateur simulé par curl sur le Pi.
# Usage (sur le Pi) : python3 mesure_camera.py <mode> [spectateur 0/1]
#  actuel    : comme le banc (OpenCV par défaut, 640x480, image décodée, recompressée à 15/s)
#  direct    : JPEG de la caméra tel quel, 1280x720, sans décoder ni recompresser,
#              15 images/s envoyées (la caméra en donne 60, les autres sont jetées)
#  direct_vision : direct + copie réduite décodée à 15/s (ce dont un suivi aurait besoin)
import subprocess, sys, threading, time
import cv2
sys.path.insert(0, '/home/serge/Documents/Projet/argos_ws/essais/tourelle')
from flux_video import FluxVideo
mode = sys.argv[1]; spectateur = len(sys.argv) > 2 and sys.argv[2] == '1'
flux = FluxVideo(8091, images_par_seconde=15)
if mode == 'actuel':
    cap = cv2.VideoCapture(0); cap.set(3, 640); cap.set(4, 480)
else:
    cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG')); cap.set(3, 1280); cap.set(4, 720)
    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)     # ne pas décoder : on reçoit le JPEG brut
f = int(cap.get(cv2.CAP_PROP_FOURCC)); fourcc = ''.join(chr((f >> 8 * i) & 255) for i in range(4))
ok, img = cap.read(); time.sleep(1)
derniere_envoi = [0.0]; lues = [0]; decodees = [0]; envoyees = [0]; actif = [True]
def lire():
    derniere_vision = 0.0
    while actif[0]:
        ok, img = cap.read()
        if not ok: continue
        lues[0] += 1
        if mode == 'actuel':
            flux.publier(img)
        elif mode.startswith('direct') and time.perf_counter() - derniere_envoi[0] >= 1 / 15:
            derniere_envoi[0] = time.perf_counter()   # 15 images/s au spectateur, les autres sont jetées
            with flux.condition:
                flux.jpeg, flux.numero = img.tobytes(), flux.numero + 1
                flux.condition.notify_all()
        if mode == 'direct_vision' and time.perf_counter() - derniere_vision >= 1 / 15:
                derniere_vision = time.perf_counter()
                petite = cv2.imdecode(img, cv2.IMREAD_REDUCED_COLOR_2); decodees[0] += 1
threading.Thread(target=lire, daemon=True).start()
time.sleep(2)
if spectateur:
    curl = subprocess.Popen(['curl', '-s', '-o', '/tmp/flux.bin', '--max-time', '22', 'http://localhost:8091/flux'])
time.sleep(1)
l0, c0, t0 = lues[0], time.process_time(), time.perf_counter()
time.sleep(20)
c1, t1 = time.process_time(), time.perf_counter()
actif[0] = False
octets = ''
if spectateur:
    curl.wait(); import os; octets = f', reçu par le spectateur {os.path.getsize("/tmp/flux.bin") / 22 / 1024:.0f} Ko/s'
taille = f'{img.shape[1]}x{img.shape[0]}' if mode == 'actuel' else '1280x720 (JPEG brut)'
print(f'{mode:14s} spectateur={int(spectateur)} format {fourcc} {taille} : {(l0 and (lues[0]-l0)/(t1-t0)):.0f} images lues/s, '
      f'processeur {100*(c1-c0)/(t1-t0):.1f} % d’un cœur{octets}')
cap.release(); flux.fermer()
