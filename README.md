# Estación de adquisición y control con STM32

Proyecto final de la asignatura Sistemas Embebidos del programa de Ingeniería Electrónica de la Universidad Tecnológica de Pereira.

El proyecto consiste en una estación de adquisición y control desarrollada con una STM32F411CEU6 (Black Pill) y una interfaz gráfica en Python. La comunicación entre ambos se realiza mediante USB CDC, utilizando un puerto serial virtual.

## Funcionalidades

- Control independiente de dos salidas digitales.
- Escaneo, lectura y escritura de dos expansores PCF8574 mediante I2C.
- Control de ocho LEDs mediante tres pulsadores físicos y desde la interfaz gráfica.
- Generación de PWM en dos canales con frecuencia y ciclo de trabajo ajustables.
- Adquisición de dos canales analógicos mediante ADC y DMA.
- Visualización de señales en tiempo real y análisis de frecuencia mediante FFT.
- Selección de frecuencia de muestreo y ventana para el análisis espectral.
- Registro de comandos y respuestas de la comunicación USB.

## Hardware utilizado

- STM32F411CEU6 Black Pill.
- Programador ST-Link.
- Dos módulos PCF8574.
- LEDs y resistencias.
- Tres pulsadores.
- Potenciómetro.
- Protoboard y cables de conexión.

## Estructura del repositorio

```text
Proyecto_Final_Embebidos/
├── Firmware_STM32/
├── Interfaz_Python/
│   ├── main.py
│   └── requirements.txt
├── Informe_Tecnico/
│   └── Proyecto_Final_Embebidos.pdf
├── Video_Demostrativo/
│   └── Video_Embebidos.mp4
├── .gitignore
└── README.md
```

La carpeta `Firmware_STM32` contiene el proyecto completo de STM32CubeIDE, mientras que `Interfaz_Python` contiene la aplicación gráfica y sus dependencias. Las carpetas `Informe_Tecnico` y `Video_Demostrativo` contienen la documentación y la evidencia audiovisual del funcionamiento del sistema.

## Instalación y ejecución

### Firmware STM32

1. Abrir STM32CubeIDE.
2. Importar el proyecto ubicado en `Firmware_STM32`.
3. Conectar la Black Pill mediante el programador ST-Link.
4. Compilar y cargar el firmware en el microcontrolador.

### Interfaz gráfica

La aplicación fue desarrollada utilizando Python 3.12, CustomTkinter, pySerial, NumPy y Matplotlib.

Clonar el repositorio:

```bash
git clone https://github.com/zambrajm05/Proyecto_Final_Embebidos.git
cd Proyecto_Final_Embebidos
```

Crear y activar un entorno virtual en Windows:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
```

Instalar las dependencias:

```powershell
python -m pip install -r Interfaz_Python/requirements.txt
```

Ejecutar la aplicación:

```powershell
python Interfaz_Python/main.py
```

Una vez abierta la interfaz, conectar la Black Pill mediante USB, seleccionar el puerto COM correspondiente y presionar el botón de conexión.

## Documentación y evidencias

### Informe técnico

El informe técnico, elaborado en formato IEEE, presenta el diseño del sistema, las conexiones eléctricas, la configuración de los periféricos, el protocolo de comunicación, los cálculos teóricos y los resultados experimentales.

[Consultar informe técnico (PDF)](Informe_Tecnico/Proyecto_Final_Embebidos.pdf)

### Video demostrativo

El video presenta el montaje físico y demuestra el funcionamiento de la comunicación USB CDC, el control GPIO, los expansores I2C, la generación PWM, la adquisición ADC y el análisis FFT.

[Consultar video demostrativo (MP4)](Video_Demostrativo/Video_Embebidos.mp4)

## Estado del proyecto

- [x] Desarrollo del firmware STM32.
- [x] Desarrollo de la interfaz gráfica.
- [x] Implementación del montaje físico.
- [x] Integración y comunicación USB CDC.
- [x] Validación experimental de los periféricos.
- [x] Elaboración del informe técnico.
- [x] Grabación del video demostrativo.

**Estado: implementación finalizada y funcionamiento validado experimentalmente.**

## Autor

**José Miguel Zambrano Carmona**

Ingeniería Electrónica  
Universidad Tecnológica de Pereira  
Sistemas Embebidos — 2026