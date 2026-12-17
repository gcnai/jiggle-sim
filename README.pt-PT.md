# jiggle-sim

[English](README.md) · [日本語](README.ja.md) · [简体中文](README.zh-CN.md) · [繁體中文](README.zh-TW.md) · **Português** · [Español](README.es.md) · [한국어](README.ko.md)

Este simulador 3D representa os tecidos moles da mama (gordura e tecido glandular) como um material viscoelástico que a pele e os ligamentos sustentam junto à parede torácica.

## Como começar

Abra `index.html` num navegador compatível com WebGL. O simulador funciona num único ficheiro, sem bibliotecas externas. O idioma inicial é o inglês. Selecione Português em **Language**. O navegador guarda a sua escolha.

[Guia de utilização e modelo físico](docs/guide.pt-PT.md)

## Controlos

- Arraste o rato para rodar a vista. Use a roda do rato para aproximar ou afastar a câmara.
- Arraste o rato com a tecla `Shift` premida ou com o botão direito premido para mover o tronco. Prima `Space` para saltar.
- No painel pode escolher o movimento (caminhar, correr ou inclinar o tronco), mudar a vista, a visualização e o modelo e ajustar os ligamentos e as massas.

## Modelo físico

- Cada mola segue o modelo de sólido linear padrão. Inclui uma componente lenta de fluência com um tempo de relaxação de cerca de 1,5 s e um termo de endurecimento em função da velocidade de deformação.
- Os ligamentos superiores, septais e inframamários só atuam em tração. A curva de tensão tem a forma de um J. O navegador guarda as posições dos pontos de fixação.
- Cada lado tem três massas, uma junto à parede torácica, outra no meio e outra à superfície.
- Em cada fotograma, o simulador calcula o volume apresentado por integração numérica e ajusta a secção transversal para recuperar o volume em repouso.

Escolha a malha em **Modelo**. O navegador guarda a seleção. No primeiro modelo, o tecido da peça de roupa cobre o espaço entre as mamas de forma contínua.

- **Sem sulco entre as mamas**
- **Com sulco entre as mamas**

O QuadriFlow do Blender reconstrói a malha de cada modelo original com cerca de 13 000 vértices. As duas malhas estão incorporadas em `index.html`.

Um campo de deslocamentos move os vértices da região mamária e mantém a continuidade da pele na ligação ao tronco. O volume medido na malha determina a massa e, por conseguinte, a frequência de oscilação.

## Versão Unity

`unity/JiggleTissue` é uma adaptação para o Unity 2022.3 (Built-in Render Pipeline). Reproduz a física e a deformação dos vértices de `index.html`. `unity/JiggleTissueDemo` é um projeto de demonstração com o mesmo painel e os dois modelos. As ferramentas em `tools/` verificam a adaptação em relação a `index.html`.

[Documentação do pacote Unity](unity/JiggleTissue/README.md) (em inglês)

## Licença

[MIT](LICENSE)
