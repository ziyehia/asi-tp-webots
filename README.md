# TP 1 — Véhicules de Braitenberg

## 2. Suivi de mur sous forme matricielle

L’objectif est de longer un mur en restant à proximité. Le [contrôleur Braitenberg en C](webots/controllers/epuck_braitenberg/epuck_braitenberg.c) utilise les huit capteurs de proximité de l’e-puck. Les coefficients de départ viennent de l’exemple Braitenberg fourni avec Webots.

| Capteur | Roue gauche | Roue droite |
| --- | ---: | ---: |
| `ps0` | 150 | −35 |
| `ps1` | 100 | −15 |
| `ps2` | 80 | −10 |
| `ps3` | −10 | −10 |
| `ps4` | −10 | −10 |
| `ps5` | −10 | 80 |
| `ps6` | −30 | 100 |
| `ps7` | −20 | 150 |

À chaque cycle, la commande de chaque roue est la somme pondérée des huit mesures transformées par `1 - mesure / 512`, avec un facteur d’échelle de `0,00628`. Le calcul matriciel s’applique à chaque mesure. La commande envoyée au moteur est ensuite bornée à ±6,28 rad/s.

## 3. Vitesse et évitement d’obstacles

Le paramètre associé à la vitesse est la période de la boucle perception–action. Dans nos contrôleurs, `TIME_STEP` vaut 64 ms. Les capteurs sont échantillonnés et les commandes moteur sont actualisées pendant le même cycle. Le pas physique du monde est de 16 ms, soit quatre pas physiques par cycle du contrôleur.

Si un mur devient détectable juste après un échantillon, le robot peut avancer d’environ $vT$ avant la prochaine correction, avec $T = 0{,}064\,\mathrm{s}$ et $v$ la vitesse d’avancement en m/s. En ligne droite, pour deux roues de rayon $r$ roulant sans glisser à la même vitesse angulaire $\omega$ en rad/s, on a $v = r\omega$.

Dans le modèle simplifié d’une arrivée perpendiculaire à un mur suivie d’un quart de tour, le robot avance encore d’une distance $R$ vers le mur pendant le virage. Si les roues ont des vitesses linéaires constantes $v_g$ et $v_d$ et sont espacées de $L$, le rayon du virage est

$$
R = \frac{L}{2}\left|\frac{v_d+v_g}{v_d-v_g}\right|, \qquad v_d \ne v_g.
$$

En mesurant $d_{\text{détection}}$ depuis le bord du robot au moment où le mur devient détectable, le dégagement doit couvrir l’avance avant la correction et l’avance pendant le virage.

$$
vT + R < d_{\text{détection}}
\qquad\Longrightarrow\qquad
v < \frac{d_{\text{détection}} - R}{T}.
$$

Cette borne dépend du dégagement à la détection et du virage choisi. La valeur numérique reste à déterminer pour le cas d’approche le plus défavorable de l’environnement.

## 4. Attraction vers une source lumineuse

Le [contrôleur avec attraction lumineuse](webots/controllers/epuck_braitenberg_and_light/epuck_braitenberg_and_light.c) lit les huit capteurs `ls0` à `ls7`. Comme la mesure brute de l’e-puck diminue quand l’éclairage augmente, la contribution lumineuse utilise `1 - mesure / 4095`, ramenée dans l’intervalle [0, 1].

La matrice lumineuse relie les capteurs de droite à la roue gauche, et ceux de gauche à la roue droite. Une lumière à gauche augmente ainsi la commande de la roue droite, ce qui tend à faire tourner le robot vers la source quand la contribution lumineuse domine. Cette contribution, multipliée par le gain `1,5`, s’ajoute à celle des capteurs de proximité avant le bornage des vitesses.

## 5. Suivi collectif dans une population de robots

à faire
