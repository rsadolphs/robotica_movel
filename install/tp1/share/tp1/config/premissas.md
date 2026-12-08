# Premissas de criação e exclusão de nós

As regras abaixo descrevem o comportamento implementado em
[`TopologyGraph.cpp`](../src/TopologyGraph.cpp). Os conectores não usam a média
das posições das fronteiras; a média ainda é usada para posicionar cada nó de
fronteira.

## Criação de fronteiras

- Para navegação e esqueleto, os limites de classificação são configuráveis na
  paleta lateral: livre se o valor for finito e `< limite livre`; incerta entre
  `limite livre` e `< limite ocupado`; ocupada se for `>= limite ocupado` ou
  não finita. Os padrões são 5,0 e 10,0.
- A detecção de fronteira acompanha separadamente quais células já foram
  observadas pelo laser. Uma célula observada e classificada como livre é
  candidata a fronteira se tocar uma célula ainda não observada em qualquer uma
  das 8 direções, ou se estiver na borda do mapa. Isso evita tratar células
  observadas com evidência intermediária como espaço desconhecido. Veja
  [`detectFrontiers`](../src/TopologyGraph.cpp).
- As células candidatas são agrupadas por DBSCAN, com `eps = 3` células e
  `minPts = 5`, como na implementação anterior. O controle "MIN CLUSTER" define
  separadamente o número mínimo total de células para aceitar o cluster; o
  padrão é 10. Essa separação permite aceitar fronteiras finas e contínuas sem
  descartar cada ponto por falta de dez vizinhos locais. O tamanho da célula é
  ajustável entre 100 e 500 mm, com padrão de 150 mm; mudar esse valor limpa o
  mapa atual e a reconstrução começa com os próximos scans. Com `eps = 3`, o
  raio físico do DBSCAN varia entre 0,3 e 1,5 m (0,45 m no padrão). Veja
  [`clusterFrontiersDbscan`](../src/TopologyGraph.cpp).
- Cada cluster DBSCAN aceito gera um nó de fronteira. O grafo é recalculado
  durante o mapeamento: se a fronteira se deslocar, o nó acompanha o novo
  cluster; se deixar de existir, o nó também desaparece.
- A posição inicial da fronteira é a célula do grupo mais próxima do centroide
  das células do grupo. O nó só é movido para o esqueleto quando uma célula do
  esqueleto coincide com uma célula daquele cluster de fronteira; entre essas
  interseções, escolhe-se a mais próxima do centroide. Sem interseção, permanece
  na posição inicial.

## Criação de conectores

- O esqueleto considera livres as células conhecidas como livres e as
  desconhecidas até 10 células além dos extremos mapeados em cada direção;
  células ocupadas bloqueiam e o limite dessa região funciona como parede
  artificial. Na interface entre espaço livre e espaço incerto/desconhecido,
  a passagem exige uma faixa contígua com o mínimo configurado em cada lado da
  interface; um ressalto estreito de células incertas não pode se apoiar apenas
  numa faixa larga de células livres. Livres e incertas/desconhecidas contam
  como navegáveis para medir essa largura. Em diagonais, também se exige o
  mínimo de células navegáveis no quadrado 2x2 e ao menos um dos dois percursos
  ortogonais alternativos deve respeitar as interfaces. O padrão é 3, ajustável
  na interface entre 2 e 4 células. Isso impede o corte diagonal quando só os
  dois extremos são navegáveis e exige largura suficiente dos dois lados de
  uma interface. A mesma regra é usada nas ligações em linha de visada entre
  nós. Para evitar atravessar frestas de até uma célula, uma célula com
  pelo menos 5 vizinhos ocupados entre os 8 ao redor também bloqueia o esqueleto
  e as ligações em linha de visada. O processamento usa apenas uma vizinhança
  local 3x3 e não altera a matriz HIMM. Antes do afinamento, remove células com
  menos de 2 vizinhos navegáveis válidos; depois aplica Zhang–Suen. O grafo é
  recalculado ao alterar o mínimo pela interface. Veja
  [`findSkeletonBounds`](../src/TopologyGraph.cpp) e
  [`skeletonizeNavigableSpace`](../src/TopologyGraph.cpp).
- O esqueleto e os pontos vermelhos podem se estender pela faixa desconhecida
  limitada a 10 células além da área mapeada. A criação de conectores, porém,
  usa apenas células conhecidas como livres; ainda não há conectores
  hipotéticos na região desconhecida.
- A vizinhança do esqueleto é de 8 direções, mas uma diagonal é ignorada quando
  já existe ligação ortogonal adjacente, para não contar a mesma passagem duas
  vezes.
- Um ponto de grau efetivo `>= 3` no esqueleto gera um nó de junção;
  candidatos adjacentes são agrupados numa única posição. Junções reais do
  esqueleto são preservadas mesmo se a árvore de ligações do grafo lhes der grau
  menor.
- Dentro do grupo, escolhe-se o pixel de maior grau efetivo. Empates são
  decididos pela maior folga local em relação a paredes: distância em 8 raios,
  limitada a 32 células; células ocupadas e o exterior do mapa contam como
  bloqueio. Se ainda empatar, fica o primeiro ponto encontrado no grupo. Veja
  [`nodeAtSkeletonFeature`](../src/TopologyGraph.cpp).
- Pixels de grau 2 geram nós do tipo curva quando a mudança de direção local,
  medida usando tangentes de até 3 células para cada lado do pixel, for de pelo
  menos 30 graus. Pontos de curva adjacentes são agrupados numa posição; o ponto
  com maior mudança de direção representa a curva. Trechos retos não geram nós.

## Mesclagem e exclusão

- Nós de fronteira não são substituídos nem mesclados com conectores. Cada
  cluster DBSCAN mantém seu próprio nó de fronteira.
- Nós conectores (junções e curvas) podem ser fundidos após a criação das
  ligações quando estiverem dentro da distância configurada na paleta, de 0 a
  100 células (padrão 10; 0 desativa a fusão). A distância aumenta de 1 em 1
  célula. Se uma junção e uma curva forem fundidas, a junção é o tipo resultante.
  Fronteiras e nós de loop não são fundidos com conectores. As ligações são
  remapeadas, removendo apenas auto-ligações e duplicatas, sem descartar a
  conectividade dos vizinhos.
- Após a simplificação e a fusão, um nó de fronteira com grau 2 no grafo,
  desconsiderando ligações ao robô, é classificado como nó de loop. Esta
  classificação não implementa direcionamento nem remoção do nó.
- Nós de curva são mantidos por representarem mudanças de direção. Uma junção
  só é removida se não corresponder a um pixel de grau efetivo `>= 3` no
  esqueleto e tiver grau `<= 2` no grafo, sem contar o robô. Nesse caso,
  tentam-se ligações diretas entre seus vizinhos usando linha de visada. Veja
  [`simplifyRedundantConnectors`](../src/TopologyGraph.cpp).

## Ligações

- Todos os pares com linha de visada válida são candidatos; células ocupadas
  bloqueiam, e células desconhecidas **não** bloqueiam por si só. Porém,
  atravessar uma interface entre células livres e incertas/desconhecidas exige
  a largura mínima configurada em ambos os lados. As arestas são selecionadas
  por uma árvore geradora mínima, sem adicionar ligações redundantes entre
  todos os pares visíveis. Primeiro são conectados os nós não-robô; depois o
  robô é ligado à estrutura, para que sua posição não elimine conexões diretas
  entre os demais nós. Também são adicionados atalhos visíveis quando o caminho
  atual entre dois nós é mais de 5% maior que a ligação direta. Isso preserva
  rotas diretas realmente mais curtas sem criar todas as arestas de visibilidade.
  Veja
  [`hasClearLineOfSight`](../src/TopologyGraph.cpp) e
  [`buildGraph`](../src/TopologyGraph.cpp).
- As ligações selecionadas podem ser atalhos de linha de visada, não
  necessariamente seguir o esqueleto.

## Identidade dos nós

- IDs são mantidos entre recálculos associando nós próximos da mesma família:
  conectores entre si, fronteiras/loops entre si e robô com robô. A associação
  escolhe os pares mais próximos até 10 células; nós sem correspondência recebem
  um novo ID. Assim, a ordem interna do vetor pode mudar sem renumerar os IDs
  exibidos. Veja [`assignStableNodeIds`](../src/TopologyGraph.cpp).
