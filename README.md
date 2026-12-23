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
  - **Ligne droite** (ajouts RobotixCAL) :
    - « corriger la trajectoire de … % vers la gauche / droite » : pour un robot qui dévie
      d'un côté alors que ses roues tournent autant (cause mécanique). Se règle une fois par
      robot, en commençant par 0,5 %.
    - « asservissement en ligne droite activé / désactivé » : compare les encodeurs des deux
      roues et ralentit celle qui est en avance. Désactivé par défaut, car la carte Nezha V2
      synchronise déjà bien ses moteurs ; « définir le gain de ligne droite » (sous « plus… »)
      règle la force de la correction.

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
