<h1 align="center"> Sistemas Embarcados 2026.2 </h1>
<p align="center"> 
<img src="src\img\foto_robo.png" alt="Imagem inicial" width="600" height="300" />
</p>
<h4 align="center"> Projeto Final - Disciplina de Sistemas Embarcados 2026.2 </h4>
<h4 align="center"> Engenharia de Computação/<a href="https://www.ifpb.edu.br/">IFPB</a> (ago - dez 2026) </h4>

<br>
</br>
<p align="center"> 
<a href="https://image.jimcdn.com/app/cms/image/transf/dimension=970x10000:format=gif/path/sa16dc2497d80e05e/image/icd162bb94ffa0064/version/1551588419/image.gif" target="_blank"><img src="https://image.jimcdn.com/app/cms/image/transf/dimension=970x10000:format=gif/path/sa16dc2497d80e05e/image/icd162bb94ffa0064/version/1551588419/image.gif" alt="image host" height="142px"/></a>
</p>

<br>

<div align="center">
<h4> | <a href="#contexto">Contexto</a> | <a href="#equipe">Equipe</a> | <a href="#etapas">Etapas</a> | <a href="#relatorio">Relatório</a> | <a href="#video">Vídeo</a> | <a href="#executar">Como executar</a> | <a href="#ferramentas">Ferramentas</a></h4>
</div>

<p align="center">
  <img src="./src/img/fundo.png" alt="divisor" width="100%" height="5px">
</p>

<h2 id="contexto"> 🧠 CONTEXTO E OBJETIVO</h2>

<p>O projeto consiste no desenvolvimento de um sistema embarcado para controle e monitoramento do braço robótico industrial MagniBot (5/6 DOF), utilizando o microcontrolador ESP32-S3. A solução integra o acionamento dos servomotores por sinais PWM, um sensor de distância para detecção de objetos e a sinalização visual do estado operacional por LED RGB WS2812. A arquitetura de hardware (blocos funcionais, mapeamento de pinos e alimentação) está documentada no <a href="./doc/Diagrama_de_Blocos.pdf">diagrama de blocos</a> e no <a href="./doc/Modelo_Esquematico.png">esquemático elétrico</a>.

O sistema implementa um ciclo operacional automatizado composto por quatro estados: inatividade (IDLE), varredura para localização de objetos, conclusão da varredura e deslocamento para captura, transporte e depósito. O controle das operações é realizado por meio de um botão físico multifuncional, com suporte a acionamentos simples, duplos e longos, além de um botão de emergência com acionamento por interrupção de hardware.

A instrumentação utiliza o sensor de distância ToF VL53L0X para detecção e localização de objetos, ligado ao ESP32-S3 por I2C (GPIO11 e GPIO12), conforme o <a href="./doc/Modelo_Esquematico.png">esquemático</a>. Vale registrar que, durante o desenvolvimento, não foi possível fazer esse sensor funcionar: o firmware não o encontra no endereço I2C 0x29 e, por isso, o ciclo completo de varredura e captura não pôde ser validado. Os detalhes, as tentativas de diagnóstico e as hipóteses estão no <a href="./doc/Relatorio_Final.pdf">relatório do projeto</a>.

Como complemento, o projeto prevê uma interface desktop integrada ao sistema via UART/USB-CDC, responsável por apresentar a telemetria em tempo real e um modelo tridimensional animado do braço robótico, reproduzindo suas articulações com base nos ângulos teóricos derivados dos sinais PWM. A interface também disponibiliza comandos virtuais para interação com o sistema.

O objetivo é desenvolver uma solução embarcada integrada, capaz de controlar a movimentação do braço robótico, oferecer mecanismos de segurança e demonstrar seu comportamento por meio de uma representação digital dinâmica. A análise da arquitetura, a justificativa das estratégias de implementação e os resultados obtidos (incluindo as limitações) estão reunidos no <a href="./doc/Relatorio_Final.pdf">relatório do projeto final</a>.</p>

<p align="center">
  <img src="./src/img/fundo.png" alt="divisor" width="100%" height="5px">
</p>

<h2 id="equipe"> 👥 EQUIPE</h2>

- **Aluna/dev:** <a href="">Agatha Soares Neves</a>
- **Aluna/dev:** <a href="http://lattes.cnpq.br/2405746986360435">Anna Lígia Alves Nogueira</a>
- **Aluno/dev:** <a href="">Diogo Roberto Santos Lira</a>
- **Aluno/dev:** <a href="">Edriel Jose Pacifico Gama</a>

- **Prof. Dr. responsável:** <a href="https://www.escavador.com/sobre/1746665/alexandre-sales-vasconcelos">Alexandre Sales Vasconcelos</a>

<p align="center">
  <img src="./src/img/fundo.png" alt="divisor" width="100%" height="5px">
</p>

<h2 id="etapas"> 📑 ETAPAS DE DESENVOLVIMENTO</h2>

### Etapa 1: Diagramas em Bloco e Esquemático 

O diagrama de blocos mostra a visão funcional do sistema (ESP32-S3, atuadores, sensor, botões, LED, fontes de 3V3 e 5V e as conexões USB para a interface digital e o monitor serial). O esquemático detalha as ligações elétricas, o mapeamento de pinos e os componentes passivos (resistores de pull-up do I2C e de pull-down dos botões). Ambos são analisados em detalhe nas seções 2 e 3 do [relatório do projeto](./doc/Relatorio_Final.pdf).

- ⚙️ **Diagrama em Blocos:** [`Diagrama em Blocos`](./doc/Diagrama_de_Blocos.pdf)
- 💻 **Diagrama Esquemático:** [`Diagrama Esquemático`](./doc/Modelo_Esquematico.png)

### Etapa 2: Firmware e Interface 3D

Desenvolvimento do firmware em C (ESP-IDF e FreeRTOS), com módulos para servos, botões, sensor ToF e LED, e da interface de Gêmeo Digital 3D em Python. As estratégias adotadas (PWM de 14 bits, máquina de estados, gestos do botão, parada de emergência por interrupção e telemetria teórica) estão justificadas na seção 3 do [relatório](./doc/Relatorio_Final.pdf).

### Etapa 3: Relatório do Projeto Final

- 📄 **Relatório:** [`Relatório do Projeto Final (PDF)`](./doc/Relatorio_Final.pdf)

<p align="center">
  <img src="./src/img/fundo.png" alt="divisor" width="100%" height="5px">
</p>

<h2 id="relatorio"> 📄 RELATÓRIO DO PROJETO FINAL</h2>

O [relatório do projeto final](./doc/Relatorio_Final.pdf) reúne:

- A análise da arquitetura de hardware, a partir do [diagrama de blocos](./doc/Diagrama_de_Blocos.pdf) e do [esquemático](./doc/Modelo_Esquematico.png);
- A justificativa das estratégias de implementação do firmware e da interface 3D;
- Os resultados obtidos e as limitações do projeto, em especial a falha na inicialização do sensor VL53L0X.

<p align="center">
  <img src="./src/img/fundo.png" alt="divisor" width="100%" height="5px">
</p>

<h2 id="video"> 🎥 VÍDEO DE DEMONSTRAÇÃO</h2>

Vídeo explicativo do projeto: <a href="https://youtu.be/VJhIDp68CJk">https://youtu.be/VJhIDp68CJk</a>

<p align="center">
  <img src="./src/img/fundo.png" alt="divisor" width="100%" height="5px">
</p>

<h2 id="executar"> ▶️ COMO EXECUTAR O MODELO 3D (GÊMEO DIGITAL)</h2>

A interface desktop (`modelo_3d.py`) mostra o modelo tridimensional do MagniBot e a telemetria, e envia os comandos virtuais (`CMD:START` e `CMD:ESTOP`) ao ESP32-S3.

**1. Instale as bibliotecas** (recomenda-se usar um ambiente virtual):

```bash
pip install PySide6 pyqtgraph pyserial numpy numpy-stl PyOpenGL
```

**2. Conecte as duas portas USB-C do ESP32-S3 ao computador:** é necessário utilizar **dois cabos USB** conectados simultaneamente da ESP32-S3 para o PC, separando a comunicação em duas interfaces seriais distintas:

- **Porta `ACM0` — Gêmeo Digital:** exclusiva para a comunicação com a interface 3D (`modelo_3d.py`), responsável pela telemetria e envio de comandos (no Linux aparece como `/dev/ttyACM0` e, no Windows, como uma das portas `COMx`).
- **Porta `ACM1` — Monitor Serial:** exclusiva para o monitor serial, usada para visualizar logs e mensagens de depuração do firmware (no Linux aparece como `/dev/ttyACM1` e, no Windows, como a segunda porta `COMx`).

**3. Execute a interface**, a partir da pasta onde está o arquivo:

```bash
python3 modelo_3d.py
```

Observações:

- A comunicação serial usa 115200 bps. Certifique-se de que a interface 3D esteja apontando para a porta `ACM0` (ou a `COMx` equivalente) e o monitor serial para a `ACM1`; caso o sistema operacional atribua nomes diferentes, ajuste a porta no código antes de executar.
- A interface possui um simulador offline (`DemoSimulator`) para testar o modelo 3D sem o braço conectado.
- O `numpy-stl` permite carregar as malhas CAD em `.STL`; sem elas, a interface usa uma geometria paramétrica de contingência.
- O modelo exibe a pose **teórica** do braço, derivada dos sinais PWM comandados, e não uma medição real das juntas.

<p align="center">
  <img src="./src/img/fundo.png" alt="divisor" width="100%" height="5px">
</p>

<h2 id="ferramentas"> 🛠️ FERRAMENTAS E TECNOLOGIAS UTILIZADAS</h2>

- **Microcontrolador:** ESP32-S3 (ESP-IDF)
- **Linguagem:** C
- **Comunicação:** Dupla interface UART / USB-CDC (`ACM0` para o Gêmeo Digital e `ACM1` para o Monitor Serial)
- **Atuação:** Servomotores MG995 e SG90 (PWM)
- **Sensores:** VL53L0X (ToF)
- **Sinalização:** LED RGB WS2812
- **Simulador:** Wokwi Simulator
- **IDE e Desenvolvimento:** VS Code
- **Documentação e Diagramas:** PlantUML / Excalidraw / EasyEDA (esquemático)
- **Relatório:** LaTeX
- **Modelagem 3D e Interface:** Modelo tridimensional do MagniBot e interface desktop
- **Versionamento:** Git / GitHub