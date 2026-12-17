# jiggle-sim

[English](README.md) · [日本語](README.ja.md) · [简体中文](README.zh-CN.md) · [繁體中文](README.zh-TW.md) · [Português](README.pt-PT.md) · **Español** · [한국어](README.ko.md)

Este simulador 3D representa el tejido blando de las mamas (grasa y tejido glandular) como un material viscoelástico que la piel y los ligamentos sujetan a la pared torácica.

## Inicio

Abre `index.html` en un navegador compatible con WebGL. Todo funciona en un solo archivo, sin bibliotecas externas. El idioma inicial es el inglés. Elige español en **Language**. El navegador recordará tu elección.

[Guía de uso y modelo físico](docs/guide.es.md)

## Controles

- Arrastra para girar la vista. Usa la rueda del ratón para acercar o alejar la cámara.
- Arrastra con `Shift` pulsada o con el botón derecho del ratón para mover el torso. Pulsa `Space` para saltar.
- En el panel puedes elegir el movimiento (caminar, correr o inclinar el torso), cambiar la vista, la visualización y el modelo, y ajustar los ligamentos y las masas.

## Modelo físico

- Cada resorte sigue el modelo de sólido lineal estándar. Incluye un componente lento de fluencia con un tiempo de relajación de unos 1,5 s y un término de endurecimiento por velocidad de deformación.
- Los ligamentos superiores, septales e inframamarios solo trabajan a tracción. Su curva de tensión tiene forma de J. El navegador guarda las posiciones de los anclajes.
- Cada lado tiene tres masas, una junto a la pared torácica, otra en el centro y otra en la superficie.
- En cada fotograma se calcula el volumen visible por integración numérica y se ajusta la sección transversal para recuperar el volumen en reposo.

Elige una malla en **Modelo**. El navegador guarda la selección. En el primer modelo, la tela cubre de forma continua el espacio entre las mamas.

- **Sin surco entre los senos**
- **Con surco entre los senos**

QuadriFlow de Blender reconstruye la malla de cada modelo original con unos 13 000 vértices. Ambas mallas están integradas en `index.html`.

Un campo de desplazamiento mueve los vértices de la zona mamaria y mantiene la continuidad de la piel en la unión con el torso. El volumen medido en la malla determina la masa y, con ella, la frecuencia de oscilación.

## Versión para Unity

`unity/JiggleTissue` es una adaptación a Unity 2022.3 (Built-in Render Pipeline). Reproduce la física y la deformación de los vértices de `index.html`. `unity/JiggleTissueDemo` es un proyecto de demostración con el mismo panel y los dos modelos. Las herramientas de `tools/` comprueban la adaptación con respecto a `index.html`.

[Documentación del paquete de Unity](unity/JiggleTissue/README.md) (en inglés)

## Licencia

[MIT](LICENSE)
