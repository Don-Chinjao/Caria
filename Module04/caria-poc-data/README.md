# Caria POC : données live simulées, 1.6 HDi 110/112 (PSA)

Jeux de données pour tester le POC Caria. Pour chaque cas, on fournit un enregistrement de données live (capteurs et consignes) et une courte description du symptôme. Caria doit retrouver la pièce en cause.

## Contenu

| Dossier / fichier | Contenu | À donner à Caria ? |
| --- | --- | --- |
| `reference/healthy_baseline_live_data.csv` | Moteur sain, même protocole d'essai | Oui, comme point de comparaison |
| `cases/case_XX_live_data.csv` | Enregistrement live d'un véhicule | Oui |
| `cases/case_XX_symptom.json` | Véhicule, plainte du client, conditions, codes défaut lus | Oui |
| `data_dictionary.csv` | Signification et unité de chaque colonne | Oui |
| `answer_key/answer_key.json` | La vraie panne, les preuves attendues, le test de confirmation | **Non, jamais** : il sert à noter Caria |
| `generator/generate.py` | Le simulateur qui produit tous les fichiers | Non |

Les numéros de cas sont neutres (case_01 à case_09) pour que le nom du fichier ne trahisse pas la panne.

## Les 9 cas

| Cas | Véhicule | Symptôme (résumé) | Codes |
| --- | --- | --- | --- |
| case_01 | 308 1.6 HDi 110 | Manque de puissance progressif, ni fumée ni voyant | aucun |
| case_02 | C4 1.6 HDi 110 | Perte de puissance, sifflement, fumée noire, mode dégradé | P0299 |
| case_03 | Partner 1.6 HDi 112 | Aiguille de température en bas, consommation en hausse | aucun |
| case_04 | Berlingo 1.6 HDi 110 | Fumée noire, manque de reprise | P0400 |
| case_05 | 207 1.6 HDi 110 | Démarrage long à chaud, perte de puissance en haut des tours | P0087 |
| case_06 | 3008 1.6 HDi 112 | « Système antipollution défaillant », perte de puissance | P2463 |
| case_07 | C4 Picasso 1.6 HDi 112 | Perte de puissance brutale vers 3000 tr/min | P0234 |
| case_08 | 308 SW 1.6 HDi 112 | Ralenti irrégulier, claquement | aucun |
| case_09 | C3 1.6 HDi 110 | « Manque de reprise », rien de précis | aucun |

Plusieurs cas se ressemblent volontairement : quatre donnent une « perte de puissance ». Seule une lecture croisée des signaux permet de les départager. C'est ce que Caria doit montrer.

## Protocole d'essai (identique pour tous les enregistrements)

1. Ralenti moteur chaud, 30 s
2. Montée à 2500 tr/min à vide, maintien 20 s, retour au ralenti
3. Essai routier en 3e : stabilisé à 1500 tr/min, puis pleine charge jusqu'à 4000 tr/min (ou 22 s au maximum), puis lever de pied

Un point toutes les 0,5 s, soit environ 180 à 200 lignes par fichier. La durée de la pleine charge est elle-même un indice : environ 12 s sur un moteur sain, plus quand il manque de la puissance.

## Comment les valeurs sont produites

Il s'agit d'un **modèle physique simplifié**, pas d'enregistrements réels Diagbox ni de données constructeur. Les consignes suivent des cartographies plausibles pour un 1.6 HDi 110/112 (rail jusqu'à 1600 bar, suralimentation vers 2250 mbar absolus en pleine charge, débit d'air vers 300 kg/h à 3000 tr/min).

Les régulations du calculateur sont simulées :
- boucle de suralimentation par l'actionneur turbo ;
- EGR pilotée sur le débit d'air mesuré ;
- pression rail par le régulateur de débit ;
- limiteur de fumée sur le débit injecté ;
- passage en mode dégradé quand un écart dure plus de 2 s.

Chaque panne modifie la physique, et ce sont les régulations qui produisent ensuite les écarts. Une panne apparaît donc sur plusieurs signaux à la fois, comme sur une vraie voiture.

Limites à connaître :
- Les ordres de grandeur sont plausibles mais n'ont pas été validés par un mécanicien. Faites relire au moins le cas sain et deux cas de panne par un professionnel avant la soutenance.
- Les codes défaut sont des codes OBD génériques choisis pour leur cohérence. Un calculateur PSA peut remonter d'autres codes ou des libellés différents.
- Les 110 ch (DV6TED4) et 112 ch (DV6C) partagent ici les mêmes cartographies, ce qui est une simplification.
- Les mêmes données ont servi à écrire le corrigé : un bon score sur ces 9 cas prouve que Caria sait lire des signatures cohérentes, pas qu'il est juste sur de vraies voitures.

## Régénérer ou ajouter des cas

```bash
python generator/generate.py .
```

Le script est déterministe (graines fixes) : les mêmes fichiers ressortent à chaque fois. Pour un nouveau cas, ajoutez une panne dans `simulate()`, une ligne dans `CASES` et une entrée dans `ANSWERS`.
