# RobotixCAL-PlanetX

Extension MakeCode pour micro:bit, conçue pour l'enseignement de la robotique, avec tous
les blocs traduits en français :

- **PlanetX** : capteurs et modules de la série PlanetX d'ELECFREAKS (fork de
  [pxt-PlanetX](https://github.com/elecfreaks/pxt-PlanetX) v1.6.3, traduction française
  complétée et info-bulles en français).
- **Nezha V2** : carte moteurs Nezha V2 (catégorie « Nezha V2 »), reprise de
  [pxt-nezha2](https://github.com/elecfreaks/pxt-nezha2) v1.2.6 :
  - **Moteurs** : faire tourner un moteur (tours, degrés, secondes), amener à un angle,
    démarrer / arrêter, lire l'angle et la vitesse, remise à zéro.
  - **Déplacement du robot** : choix des moteurs gauche/droite, avancer/reculer,
    avancer d'une distance (cm/pouces), pivoter d'un angle, réglage des roues.
  - **Asservissement en ligne droite** (ajout RobotixCAL) : les blocs « avancer » comparent
    les encodeurs des deux roues et ralentissent celle qui est en avance, pour que le robot
    roule droit même si les moteurs ne sont pas identiques. Actif par défaut ; le bloc
    « asservissement en ligne droite activé / désactivé » redonne le comportement d'origine,
    et « définir le gain de ligne droite » (sous « plus… ») règle la force de la correction.

## Installation dans MakeCode

1. Ouvrir un projet sur https://makecode.microbit.org
2. **Extensions** (dans la liste des blocs)
3. Coller l'adresse : `https://github.com/Garrylou/RobotixCAL-PlanetX`
4. Mettre l'éditeur en français (engrenage → Langue → Français)

> Ne pas ajouter en même temps l'extension officielle `pxt-nezha2` dans un projet :
> les deux définissent les mêmes blocs `nezhaV2`.

## Crédits

- Extensions originales : [ELECFREAKS Co.,Ltd.](https://github.com/elecfreaks)
  ([pxt-PlanetX](https://github.com/elecfreaks/pxt-PlanetX),
  [pxt-nezha2](https://github.com/elecfreaks/pxt-nezha2))
- Traduction française : RobotixCAL
- Licence : MIT
