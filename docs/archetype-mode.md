# Modo arquetipos: planteamiento

El coche se hace con dos suspensiones vanilla completas, elegidas por tipo, y un chasis cuya única función es unirlas.
Los coches del juego se citan por tipo de suspensión, no por nombre.

Medido 2026-12-22 sobre los archivos del juego y el log del probe v4. Los resultados "en el juego" son de pruebas reales.

## 1. Qué hace estable a un jbeam

El juego avanza a pasos de dt = 1/2000 s. Una vibración que se invierte en cada paso crece si, para el coche entero,

    lambda = mayor autovalor de M^-1 (K dt^2 + 2 C dt)  >=  4

K y C se montan con todas las vigas `|NORMAL` (`beamSpring`, `beamDamp`), M con `nodeWeight`. La amortiguación **cuenta en contra**.
Con `dampCutoffHz` la amortiguación de esa viga no se suma. La documentación oficial describe el mecanismo (demasiada rigidez o
amortiguación para el peso del nodo) sin dar un límite; el límite sale de la fórmula y encaja con todo lo probado:

| Coche | lambda | modos >= 4 | En el juego |
|---|---|---|---|
| 14 vanilla (configuración por defecto) | 3,68 a 3,99 | 0 | bien |
| Stratos D (base sin ajustar) | 3,91 | 0 | funciona |
| Stratos S, S3 | 3,89 / 3,84 | 0 | cargan (vibran por vigas rotas en la torreta) |
| Stratos A, B, C | 4,00 / 4,23 / 4,63 | 1 / 3 / 4 | inestables |
| Stratos v3 | 5,06 | 1 | inestable |
| Probe v2 | 3,96 | 0 | sin vibración; se deforma por uniones a cero |
| Probe v4 | **4,03 en `sk13`** | 1 | `sk13` a 30 m/s desde 0,14 s |
| Probe v5 (fase 1: doble triángulo delante, McPherson detrás, 1002 kg de nodos) | 3,54 | 0 | **rueda**: recto (0,6 m en 59 m), gira a los dos lados, frena, 0 daños |
| Probe v6 (otro donante delante, en los puntos del SVJ, detrás como v5) | 3,11 | 0 | **rueda**, gira ±34°, 0 daños |
| Probe v7 (los dos ejes en los puntos del SVJ) | 3,13 | 0 | **rueda**: recto (0,7 m en 57 m), gira ±32 a 34°, cae 40 cm, 0 daños |
| Probe v8 (chasis de la malla, 822,1 kg con ruedas) | 3,71 | 0 | **rueda**, cae 40 cm, 0 daños |
| Probe v9 (v8 + caída estática + carrocería del SVJ) | 3,71 | 0 | **rueda**, 0 daños; caída en reposo -2,2 / -1,9 grados |
| Probe v13 (v9 + ejes de referencia y límites en la suspensión) | 3,71 | 0 | **rueda**, cae 40 cm, `getSectionDamageSum` 0 |
| Segundo coche v1 (delantero, 4x4, McPherson) | 3,78 | 0 | pierde las ruedas delanteras a los 0,1 s |
| Segundo coche v4 | 3,40 | 0 | **rueda**, cae 40 cm, `getSectionDamageSum` 0 |

El índice por nodo que usábamos (suma de k / m) no sirve de límite: `sk13` tenía 4,28 y hay nodos vanilla estables con más de 5.

Fuera de la cuenta: ruedas y vigas `BOUNDED` (hasta v9 también hidros, raíles y barras de torsión). Lambda < 4 es necesario, no suficiente.

### Las reglas

1. **lambda <= 3,8** en el coche entero. Si un modo pasa: primero ablandar vigas *del chasis* de ese modo, después dar peso a sus nodos.
   Nunca tocar las vigas del donante.
2. **Ninguna viga con rigidez cero.** Si no cabe, se baja la de las vecinas o se añade peso, o se da error.
3. **Todo nodo sujeto en las tres direcciones** por vigas con rigidez (o una soldadura a un nodo que lo esté).
   La estructura sin suspensiones no tiene más modos libres que los 6 de cuerpo rígido.
4. **Amortiguación baja**: unos 100 a 150 N s/m en estructura. Nuestras uniones llevaban 725 a 800 y gastaban 1 de los 4 puntos.
5. **Pocas vigas y suficientes**, no mallas de todos con todos: cada viga gasta margen en sus dos nodos.
6. **Nada de uniones muy cortas** (< 0,12 m) entre nodos distintos: se funden en uno.

## 2. Qué fallaba en el probe

| Fallo | Dónde | Efecto |
|---|---|---|
| Se escribe rigidez 0 cuando un nodo agota su presupuesto | `rigidity.beam_values`, `scratch._Car.beam` | v1 y v2: anclajes colgando |
| Al poner esas uniones a 3 MN/m, lambda pasa de 3,96 a 4,03 | `fix3.py` (scratchpad) | v3 y v4: **la vibración** |
| `extract` sigue las vigas de la suspensión hacia la carrocería, pero no las de la carrocería hacia la suspensión | `susp_donor.extract` | `rsm1l/r` (torreta trasera, 11 a 15 vigas del donante) queda **sin ninguna viga**: el amortiguador empuja un nodo suelto y **el eje trasero se hunde** |
| Cada anclaje se convierte en un nodo de 8 kg atado a los 4 nodos de chasis más cercanos, a menudo en un mismo plano | `susp_donor.place` | 560 kg de más, anclajes blandos de lado |

## 3. El modo

    SVJ -> tipo por eje -> donante por tipo -> módulo completo -> chasis de unión -> control -> peso -> mallas

### 3.1 El módulo

La unidad que se copia no es la suspensión sola. Es:

- la suspensión: buje, brazos, muelle, amortiguador, dirección, subchasis, raíles, barras de torsión, soldaduras;
- **sus anclajes**: todo nodo de la carrocería del donante unido a ella, *en los dos sentidos*, con su peso y posición de origen;
- **las vigas del donante entre esos anclajes**, con sus valores.

Se dejan fuera los anclajes de piezas que no son estructura (asientos, escape, puertas, aletas, cristales, motor).

Así el módulo llega con la misma sujeción con la que funciona en su coche. En estos ejes los anclajes ya son un cuerpo rígido por sí
solos (0 modos libres). En el resto se completan con pocas vigas entre anclajes.

| Tipo | Donantes medidos | Con anclajes rígidos (0 modos libres) | El resto |
|---|---|---|---|
| Delantera McPherson | 13 | 6 | 1 a 15 |
| Delantera doble triángulo | 10 | 2 | 2 a 26 |
| Trasera McPherson | 2 | 1 | 10 |
| Trasera doble triángulo | 3 | 0 | 5 a 24 |
| Trasera multibrazo | 6 | 0 | 1 a 15 |
| Trasera brazo semitirado | 2 | 1 | 8 |
| Trasera eje torsional | 3 | 3 | |
| Trasera eje rígido | 8 | 0 | 7 a 26 |

Los tipos están deducidos de geometría y nombres.

### 3.2 Elegir donante

Mismo tipo (obligatorio); después, por este orden: vía dentro de +-10 %, menos modos libres, peso por eje parecido, dirección al mismo
lado del eje. Para el Stratos (vías 1,443 / 1,547) salieron un doble triángulo delantero (vía 1,34, 3 modos libres) y un McPherson
trasero (vía 1,50, 0 modos libres); los del primer probe tenían 15 y 10.

### 3.3 Colocarlo

Cada lado se mueve entero a su centro de rueda; los nodos del plano central, a la media. Solo cambian de largo las vigas que cruzan
el centro. Muelles y amortiguadores se escalan con el peso del eje, como ahora.

### 3.4 El chasis

Solo une. Son nodos propios únicamente donde los anclajes no llegan: suelo, montantes y techo entre los dos módulos.

1. Los anclajes de los dos módulos **son** nodos del chasis; desaparecen los `bfp_` de 8 kg y sus uniones.
2. Si a un grupo de anclajes le faltan vigas para ser rígido, se añaden las mínimas entre ellos.
3. Se unen el grupo delantero, el habitáculo y el trasero por una celosía: cada nodo del chasis a 3 a 6 vecinos no coplanarios.
4. El motor y la caja se atan a nodos del módulo de su lado y del habitáculo.
5. Se mide lambda y se corrige según la regla 1.

### 3.5 Controles antes de escribir el zip

lambda, vigas a cero, modos libres de la estructura, nodos sin soporte. Si uno falla no se saca el coche. El de lambda se aplica
también a los coches hechos por ajuste: habría parado A, B, C y v3 sin abrir el juego.

## 4. Los puntos del SVJ

Un módulo copiado tiene la cinemática del donante: sus puntos quedan a 7 a 17 cm de los del SVJ. Eso choca con la regla de que los
puntos del SVJ son obligatorios. Va por fases: primero un coche que ruede con módulos intactos, y sobre él llevar los pivotes y el buje a
los puntos del SVJ, comprobando los controles en cada paso. Hasta entonces el coche **no** cumple la geometría del SVJ y debe decirlo.

**Hecho (v7, 2026-12-22, `svj_points.py`).** Todos los puntos a 0,0 mm; convergencia y caída iguales a las del SVJ entre -80 y +80 mm
(a 0,02 grados); en reposo los muelles miden 284 y 479 mm frente a 286 y 478 del SVJ. El donante delantero se cambió por otro:
el SVJ lleva la dirección por delante del eje y el primero por detrás, así que el lado de la dirección es obligatorio al elegir donante.

Pendiente: el tope de goma del donante actúa a unos 30 mm de subida en los dos
ejes; una caja de dirección (en vez de cremallera) da error.

## 5. Fases

| Fase | Qué | Hecho cuando |
|---|---|---|
| 1 | Control de lambda; sin vigas a cero; módulos con anclajes; chasis de unión | un probe rueda sin vibrar ni romper (**hecho**, v5, 2026-12-22) |
| 2 | Catálogo automático de suspensiones por tipo y elección de donante | la elección sale sola del SVJ (**hecho**, 2026-12-22; tres coches probados en el juego) |
| 3 | Pivotes y buje en los puntos del SVJ | convergencia y caída a menos del 20 % del SVJ (**hecho**, v7, 2026-12-22) |
| 4 | Chasis con la forma de la malla, peso del SVJ (822 kg) | peso a menos del 10 % (**hecho**, v9: 822,1 kg, CG 1,282 m, torsión 5168 Nm/grado, 2026-12-22) |
| 5 | Puertas, capós y mallas | |

### Fase 2: la elección (2026-12-22, `donor_choice.py`, `tools/svj_archetype.py`)

    python tools/svj_archetype.py <coche.svj.json> --id <id> --name "<nombre>"      (--list: solo la clasificación)

- El tipo no se decide con una etiqueta: la suspensión de cada coche del juego se coloca de verdad en los puntos del SVJ y solo compiten
  las que entran y pasan los límites de nodos y las curvas de convergencia y caída.
- Coste: cuánto cambian de largo las vigas, cuánto se mueven los nodos, carga por rueda, rigidez perdida por los límites y lado de la
  cremallera. Si el coche no pasa los controles, se prueba la siguiente pareja (hasta 4).
- Motor, caja, llantas y neumáticos salen del catálogo; lo que el SVJ no dice toma un valor por defecto y se avisa.
- En el eje trasero McPherson entra un solo donante: no hay alternativa si falla.
- Si el SVJ no da ralentí se toma uno con el 40 % del par máximo: con las 900 rpm del motor donante el motor se calaba al frenar.
- Probados en llano, curvas, a fondo, frenada fuerte y caída de 40 cm: motor central (144 km/h) y 4x4 delantero (112 km/h), bien; motor
  trasero con brazos de 1,27 m (119 km/h), sin roturas, pero el eje trasero flexa alrededor de 1 grado de convergencia en marcha.
- Los SVJ de RBR pueden traer brazos de más de un metro que cruzan el centro: son los del simulador, no un error.
- 22 de los 67 SVJ de RBR traían los extremos de muelles y amortiguadores en los ejes antiguos (fallo del conversor de RBR, archivos ya
  corregidos). Con copias corregidas a mano, 66 de los 67 encuentran donante en los dos ejes; al otro le faltan datos de dirección.

### Lo que enseñó el segundo coche (2026-12-22)

- lambda < 4 no basta en la suspensión: con 3,74 calculado, las bieletas de dirección rompían; con 3,40 aguantan. El cálculo cuenta ahora
  guías, hidráulicos y barras de torsión, y los nodos de la suspensión tienen un tope de 3,4.
- Al fundir dos nodos del donante en uno quedan barras repetidas; se deja una por par.
- La malla del SVJ puede traer ruedas, frenos y faldillas: fuera del chasis, o el suelo se pone a 2 cm. Ningún nodo a menos de 60 mm.
- Un nodo a menos de 30 mm de un triángulo de la chapa que no es suyo choca con él para siempre (27 kN en reposo): sin `selfCollision`.
- `beamstate.damage` no ve los roces con el suelo; `getSectionDamageSum` sí. Hay que mirar los dos: un coche de serie marca 0.
- El nodo de referencia trasero colgaba de tres barras en un mismo plano y giraba los ejes 8 a 12 grados en marcha; con dos barras al otro lado, 0 grados (v4).

Pendiente: inercia de guiñada un 24 % alta en el primero; frenos por defecto; barras estabilizadoras y topes de goma del SVJ sin usar;
puertas y capós fijos; las ruedas de la malla también entran en el ajuste por morph.
