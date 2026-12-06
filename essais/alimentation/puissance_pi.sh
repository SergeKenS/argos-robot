# Puissance du Pi 5 mesurée par sa puce d alimentation (PMIC), moyenne de 10 lectures.
# Usage sur le Pi : bash essais/alimentation/puissance_pi.sh
for i in $(seq 10); do vcgencmd pmic_read_adc; sleep 1; done | awk '
/current/ {split($1,a,"_A"); n=a[1]; sub(/.*=/,"",$2); sub(/A/,"",$2); I[n]+=$2}
/volt/ {split($1,a,"_V"); n=a[1]; sub(/.*=/,"",$2); sub(/V/,"",$2); V[n]+=$2}
END {t=0; for (n in I) if (n in V) {p=I[n]*V[n]/100; t+=p; printf "%-10s %.2f W\n", n, p}; printf "TOTAL      %.2f W\n", t}' | sort -k2 -n -r

