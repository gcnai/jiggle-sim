# Simulador de oscilaciones 3D

[English](guide.md) · [日本語](guide.ja.md) · [简体中文](guide.zh-CN.md) · [繁體中文](guide.zh-TW.md) · [Português](guide.pt-PT.md) · **Español** · [한국어](guide.ko.md)

[README](../README.es.md)

Este simulador 3D representa el tejido blando de las mamas (grasa y tejido glandular) como un material viscoelástico que la piel y los ligamentos sujetan a la pared torácica.

Abre `index.html` en un navegador compatible con WebGL. Todo funciona en un solo archivo, sin bibliotecas externas. El idioma inicial es el inglés. Elige español en **Language**. El navegador recordará tu elección.

## Controles

- Arrastra para girar la vista. Usa la rueda del ratón para acercar o alejar la cámara.
- Arrastra con `Shift` pulsada o con el botón derecho del ratón para mover el torso. Pulsa `Space` para saltar.
- En el panel puedes elegir el movimiento (caminar, correr o inclinar el torso), cambiar la vista, la visualización y el modelo, y ajustar los ligamentos y las masas.

## Parámetros

- **Ángulo de inclinación** — Los valores negativos inclinan el torso hacia atrás.
- **Fuerza del ligamento superior** — Su función principal es sostener el peso.
- **Fuerza del ligamento septal** — Tira de la parte anterior hacia la pared torácica.
- **Fuerza del ligamento inframamario** — Limita el rebote hacia arriba.

## Puntos de control

Ambos lados se mueven de forma simétrica. Activa **Mostrar masas y resortes** y arrastra los marcadores en un plano paralelo a la pantalla.

Los cuadrados representan los anclajes de los ligamentos. Al moverlos cambian la dirección y la tensión de los ligamentos. La forma en reposo se mantiene.

Los círculos blancos indican las posiciones de equilibrio de las masas. Al moverlos cambia la forma en reposo.

## Gráfico y mediciones

El gráfico muestra el desplazamiento de la masa anterior izquierda respecto al torso durante los últimos 6 s. La vista frontal traza los últimos 2 s. Cada lectura de desplazamiento es la diferencia entre el máximo y el mínimo en esos 2 s.

## Modelo físico

### Viscoelasticidad

Cada resorte sigue el modelo de sólido lineal estándar. Incluye un componente lento de fluencia con un tiempo de relajación de unos 1,5 s y un término de endurecimiento por velocidad de deformación.

Un resorte de equilibrio actúa en paralelo con una rama que contiene un resorte y un amortiguador viscoso en serie. La resistencia aumenta con la rapidez del movimiento. Con el ajuste normal, la disipación interna de energía amortigua el movimiento en dos o tres oscilaciones.

### Ligamentos de Cooper y gravedad

La gravedad siempre apunta hacia abajo, de modo que la inclinación del torso cambia la caída del tejido. Los ligamentos superiores se orientan hacia la clavícula y ligeramente hacia dentro. Los septales unen la pared torácica con la parte anterior y los inferiores se fijan al pliegue inframamario.

En reposo, la tensión inicial de los ligamentos superiores sostiene alrededor del 45 % del peso. La piel y los tejidos sostienen el resto. Los ligamentos aportan cerca del 65 % de la rigidez vertical y se aflojan cuando disminuye la carga, por ejemplo en el punto más alto de un salto. La tensión crece lentamente al desaparecer la holgura y más rápido al superar la longitud de reposo. Bajo compresión la fuerza se anula, lo que explica la asimetría entre la subida y la bajada.

### Fluencia

Además de la respuesta rápida, hay un componente lento con un tiempo de relajación de unos 1,5 s. Al cambiar de postura lentamente, la rigidez baja hasta cerca del 35 % sin alterar la frecuencia de oscilación. Mantén el torso inclinado para observar el descenso gradual del tejido.

Las costillas resisten el movimiento hacia la pared torácica. En sentido contrario solo tiran la piel y los ligamentos. Cuanto más rápido y amplio es el movimiento desde la posición de equilibrio tras la fluencia, mayor es la resistencia. Así el tejido puede descender lentamente y el rebote se limita al correr o saltar.

### Masas acopladas

Cada lado tiene tres masas, una junto a la pared torácica, otra en el centro y otra en la superficie.

La masa anterior se mueve con retraso y la deformación se propaga como una onda. Las uniones ceden más en dirección axial que ante el esfuerzo cortante. Ajusta esta relación con **Rigidez axial / de corte**. El tejido puede estirarse o comprimirse hasta aproximadamente la mitad de su longitud original.

### Conservación del volumen

El modelo considera la grasa casi incompresible. Al estirarse hacia delante, el tejido se estrecha. La corrección inicial se reduce a la mitad porque la piel mantiene ancha la base. Un segundo ajuste conserva la longitud en la dirección del estiramiento. El error de volumen durante la oscilación vertical ronda el 0,3 %. El tejido se alarga y estrecha al estirarse, y se acorta y ensancha al comprimirse.

En cada fotograma se calcula el volumen visible por integración numérica y se ajusta la sección transversal para recuperar el volumen en reposo.

### Forma en reposo

Elige una malla en **Modelo**. El navegador guarda la selección. En el primer modelo, la tela cubre de forma continua el espacio entre las mamas.

- **Sin surco entre los senos**
- **Con surco entre los senos**

QuadriFlow de Blender reconstruye la malla de cada modelo original con unos 13 000 vértices. Ambas mallas están integradas en `index.html`.

Un campo de desplazamiento mueve los vértices de la zona mamaria y mantiene la continuidad de la piel en la unión con el torso. El volumen medido en la malla determina la masa y, con ella, la frecuencia de oscilación.

### Posición boca arriba

Solo la masa más cercana a la pared torácica descansa directamente sobre las costillas. Las otras dos comprimen la grasa intermedia y encuentran menos resistencia. La pared torácica se curva hacia las axilas, por lo que parte de la gravedad desplaza el tejido hacia fuera. El tejido se aplana y se extiende a los lados.
