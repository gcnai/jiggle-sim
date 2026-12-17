# Simulador de oscilações 3D

[English](guide.md) · [日本語](guide.ja.md) · [简体中文](guide.zh-CN.md) · [繁體中文](guide.zh-TW.md) · **Português** · [Español](guide.es.md) · [한국어](guide.ko.md)

[README](../README.pt-PT.md)

Este simulador 3D representa os tecidos moles da mama (gordura e tecido glandular) como um material viscoelástico que a pele e os ligamentos sustentam junto à parede torácica.

Abra `index.html` num navegador compatível com WebGL. O simulador funciona num único ficheiro, sem bibliotecas externas. O idioma inicial é o inglês. Selecione Português em **Language**. O navegador guarda a sua escolha.

## Controlos

- Arraste o rato para rodar a vista. Use a roda do rato para aproximar ou afastar a câmara.
- Arraste o rato com a tecla `Shift` premida ou com o botão direito premido para mover o tronco. Prima `Space` para saltar.
- No painel pode escolher o movimento (caminhar, correr ou inclinar o tronco), mudar a vista, a visualização e o modelo e ajustar os ligamentos e as massas.

## Parâmetros

- **Ângulo de inclinação** — Os valores negativos inclinam o tronco para trás.
- **Força do ligamento superior** — A sua principal função é suportar o peso.
- **Força do ligamento septal** — Puxa a parte anterior em direção à parede torácica.
- **Força do ligamento inframamário** — Limita o movimento ascendente após o ressalto.

## Pontos de controlo

Os dois lados movem-se simetricamente. Ative **Mostrar massas e molas** e arraste os marcadores num plano paralelo ao ecrã.

Os quadrados indicam as fixações dos ligamentos. Ao movê-los, altera a direção e a tensão dos ligamentos e mantém a forma em repouso.

Os círculos brancos indicam as posições de equilíbrio das massas. Ao movê-los, altera a forma em repouso.

## Gráfico e medições

O gráfico mostra o deslocamento da massa anterior esquerda em relação ao tronco nos últimos 6 s. A vista frontal traça o percurso dos últimos 2 s. Cada leitura de deslocamento corresponde à diferença entre o máximo e o mínimo nesses 2 s.

## Modelo físico

### Viscoelasticidade

Cada mola segue o modelo de sólido linear padrão. Inclui uma componente lenta de fluência com um tempo de relaxação de cerca de 1,5 s e um termo de endurecimento em função da velocidade de deformação.

Uma mola de equilíbrio atua em paralelo com um ramo composto por uma mola e um amortecedor viscoso em série. Quanto mais rápido for o movimento, maior será a resistência. Com a configuração normal, a dissipação interna de energia amortece o movimento ao fim de duas ou três oscilações.

### Ligamentos de Cooper e gravidade

A gravidade aponta sempre para baixo, pelo que a inclinação do tronco altera a forma como o tecido descai. Os ligamentos superiores orientam-se para a clavícula e ligeiramente para dentro. Os septais ligam a parede torácica à parte anterior e os inferiores fixam-se no sulco inframamário.

Em repouso, a tensão inicial dos ligamentos superiores suporta cerca de 45 % do peso. A pele e os tecidos suportam o restante. Os ligamentos contribuem com cerca de 65 % da rigidez vertical e ficam frouxos quando a carga diminui, por exemplo no ponto mais alto de um salto. A tensão aumenta lentamente quando a folga desaparece e mais depressa quando o comprimento ultrapassa o de repouso. Em compressão, a força anula-se, o que explica a assimetria entre a subida e a descida.

### Fluência

Além da resposta rápida, há uma componente lenta com um tempo de relaxação de cerca de 1,5 s. Quando a postura muda lentamente, a rigidez diminui para cerca de 35 % sem alterar a frequência de oscilação. Mantenha o tronco inclinado para observar a descida gradual do tecido.

As costelas resistem ao movimento em direção à parede torácica. No sentido oposto, só a pele e os ligamentos exercem tração. Quanto maior for a velocidade e a amplitude do movimento a partir da posição de equilíbrio após a fluência, maior será a resistência. Assim, o tecido pode descair lentamente e a oscilação mantém-se limitada durante a corrida e os saltos.

### Massas acopladas

Cada lado tem três massas, uma junto à parede torácica, outra no meio e outra à superfície.

A massa anterior é a última a mover-se e a deformação propaga-se como uma onda. As ligações cedem mais na direção axial do que ao corte. Ajuste esta relação em **Rigidez axial / de corte**. O tecido pode alongar-se ou comprimir-se até cerca de metade do comprimento inicial.

### Conservação do volume

O modelo considera a gordura praticamente incompressível. Quando o tecido se alonga para a frente, a secção transversal estreita-se. A correção inicial reduz-se a metade porque a pele mantém a base larga. Um segundo ajuste mantém o comprimento na direção do alongamento. O erro de volume durante a oscilação vertical é de cerca de 0,3 %. O tecido fica mais comprido e estreito quando esticado e mais curto e largo quando comprimido.

Em cada fotograma, o simulador calcula o volume apresentado por integração numérica e ajusta a secção transversal para recuperar o volume em repouso.

### Forma em repouso

Escolha a malha em **Modelo**. O navegador guarda a seleção. No primeiro modelo, o tecido da peça de roupa cobre o espaço entre as mamas de forma contínua.

- **Sem sulco entre as mamas**
- **Com sulco entre as mamas**

O QuadriFlow do Blender reconstrói a malha de cada modelo original com cerca de 13 000 vértices. As duas malhas estão incorporadas em `index.html`.

Um campo de deslocamentos move os vértices da região mamária e mantém a continuidade da pele na ligação ao tronco. O volume medido na malha determina a massa e, por conseguinte, a frequência de oscilação.

### Posição de barriga para cima

Só a massa mais próxima da parede torácica assenta diretamente nas costelas. As outras duas comprimem a gordura intermédia e encontram menos resistência. A parede torácica curva-se em direção às axilas, pelo que parte da força da gravidade desloca o tecido para fora. O tecido fica mais plano e espalha-se para os lados.
