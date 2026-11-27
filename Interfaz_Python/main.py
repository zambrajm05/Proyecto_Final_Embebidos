import time
import numpy as np
import customtkinter as ctk
import serial
import serial.tools.list_ports
from datetime import datetime
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.ticker import MaxNLocator

ctk.set_appearance_mode("dark")
ctk.set_default_color_theme("blue")

stm32 = None
direccion_pcf = None
valor_pcf = None
indicadores_pcf = []
indicadores_latch = []


# ==========================================
# REGISTRO DE COMUNICACION
# ==========================================

def registrar(mensaje):
    hora = datetime.now().strftime("%H:%M:%S")
    registro.configure(state="normal")
    registro.insert("end", f"[{hora}] {mensaje}\n")
    registro.see("end")
    registro.configure(state="disabled")


def limpiar_registro():
    registro.configure(state="normal")
    registro.delete("1.0", "end")
    registro.configure(state="disabled")


# ==========================================
# COMUNICACION USB
# ==========================================

def actualizar_puertos():
    puertos = [
        p.device
        for p in serial.tools.list_ports.comports()
    ]

    anterior = selector_com.get()

    selector_com.configure(
        values=puertos or ["Sin puertos"]
    )

    if anterior in puertos:
        selector_com.set(anterior)
    elif "COM5" in puertos:
        selector_com.set("COM5")
    elif puertos:
        selector_com.set(puertos[0])
    else:
        selector_com.set("Sin puertos")


def conectar():
    global stm32

    if stm32 is not None and stm32.is_open:
        return

    try:
        stm32 = serial.Serial(
            selector_com.get(),
            115200,
            timeout=1.5,
            write_timeout=1.5
        )

        stm32.reset_input_buffer()
        stm32.write(b"P")

        respuesta = stm32.readline().decode().strip()

        if respuesta == "STM32 conectado":
            estado.configure(
                text="Sistema conectado",
                text_color="#22c55e"
            )

            selector_com.configure(state="disabled")
            boton_conectar.configure(state="disabled")
            boton_actualizar.configure(state="disabled")
            boton_desconectar.configure(state="normal")

            registrar(respuesta)
            enviar_comando("G")
            if stm32 is not None:
                enviar_comando("M")
            if stm32 is not None:
                consultar_fs_adc()

        else:
            desconectar()
            registrar("Respuesta no válida")

    except Exception as error:
        desconectar()
        registrar(f"Error: {error}")


def desconectar():
    global stm32, direccion_pcf, valor_pcf
    cancelar_pwm_adc()
    detener_adc()
    cancelar_recepcion_adc()

    if stm32 is not None:
        stm32.close()
        stm32 = None

    direccion_pcf = None
    valor_pcf = None

    estado.configure(
        text="Sistema desconectado",
        text_color="#ef4444"
    )

    selector_com.configure(state="readonly")
    boton_conectar.configure(state="normal")
    boton_actualizar.configure(state="normal")
    boton_desconectar.configure(state="disabled")

    for indicador in (indicador1, indicador2):
        indicador.configure(text="--", text_color="gray")

    selector_i2c.configure(values=["Sin dispositivos"])
    selector_i2c.set("Sin dispositivos")

    estado_i2c.configure(
        text="Sin dispositivo seleccionado",
        text_color="gray"
    )

    limpiar_indicadores_pcf()

    estado_pwm.configure(text="PWM sin consultar")
    graficar_pwm(None)
    registrar("Puerto desconectado")


def actualizar_indicador(indicador, encendido):
    indicador.configure(
        text="ENCENDIDO" if encendido else "APAGADO",
        text_color="#22c55e" if encendido else "#ef4444"
    )


def enviar_comando(comando, silencioso=False):

    if stm32 is None or not stm32.is_open:
        registrar("Primero conecte el STM32")
        return None

    try:
        # El protocolo no permite mezclar respuestas binarias y de texto.
        if adc_pendiente:
            finalizar_recepcion_adc()
            if stm32 is None:
                return None
        if isinstance(comando, str):
            datos = comando.encode()
            etiqueta = comando
        else:
            datos = bytes([comando])
            etiqueta = f"0x{comando:02X}"

        stm32.write(datos)

        respuesta = stm32.readline().decode().strip()

        if not respuesta:
            registrar("Sin respuesta del STM32")
            desconectar()
            return None

        if not silencioso or not respuesta.startswith("PCF "):
            registrar(f"TX: {etiqueta} | RX: {respuesta}")

        if respuesta == "LED_1 ON":
            actualizar_indicador(indicador1, True)

        elif respuesta == "LED_1 OFF":
            actualizar_indicador(indicador1, False)

        elif respuesta == "LED_2 ON":
            actualizar_indicador(indicador2, True)

        elif respuesta == "LED_2 OFF":
            actualizar_indicador(indicador2, False)

        elif respuesta in (
            "GPIO 00", "GPIO 01",
            "GPIO 10", "GPIO 11"
        ):
            actualizar_indicador(
                indicador1, respuesta[5] == "1"
            )

            actualizar_indicador(
                indicador2, respuesta[6] == "1"
            )

        elif respuesta.startswith("PWM "):
            procesar_respuesta_pwm(respuesta)

        elif respuesta.startswith("I2C SCAN"):
            procesar_escaneo(respuesta)

        elif respuesta.startswith("PCF "):
            procesar_pcf(respuesta)

        elif respuesta.startswith("I2C ERROR"):
            estado_i2c.configure(
                text="Error de comunicación I2C",
                text_color="#ef4444"
            )
            limpiar_indicadores_pcf()

        return respuesta

    except (serial.SerialException, OSError) as error:
        registrar(f"Error de comunicación: {error}")
        desconectar()
        return None

    except Exception as error:
        registrar(f"Error de procesamiento: {error}")
        return None


# ==========================================
# FUNCIONES I2C
# ==========================================

def limpiar_indicadores_pcf():
    global valor_pcf

    valor_pcf = None

    for indicador in indicadores_pcf:
        indicador.configure(
            text="--", text_color="gray"
        )

    for indicador in indicadores_latch:
        indicador.configure(
            text="Salida: --", text_color="gray"
        )

    valor_hex.configure(text="HEX: --")
    valor_bin.configure(text="BIN: --------")


def lectura_automatica_i2c():
    # No mezclar consultas I2C con una transferencia ADC binaria.
    if (auto_i2c.get() and stm32 is not None and stm32.is_open
            and direccion_pcf is not None and pestanas.get() == "I2C"
            and not adc_activo and not adc_pendiente):
        enviar_comando("I", silencioso=True)
    ventana.after(250, lectura_automatica_i2c)


def escanear_i2c():
    global direccion_pcf

    direccion_pcf = None

    limpiar_indicadores_pcf()

    selector_i2c.configure(values=["Sin dispositivos"])
    selector_i2c.set("Sin dispositivos")

    estado_i2c.configure(
        text="Escaneando bus I2C...",
        text_color="#eab308"
    )

    ventana.update_idletasks()
    enviar_comando("H")


def procesar_escaneo(respuesta):

    direcciones = respuesta.split()[2:]

    compatibles = []

    for dato in direcciones:
        direccion = int(dato, 16)

        if (0x20 <= direccion <= 0x27 or
                0x38 <= direccion <= 0x3F):
            compatibles.append(f"0x{direccion:02X}")

    if compatibles:
        selector_i2c.configure(values=compatibles)
        selector_i2c.set(compatibles[0])

        estado_i2c.configure(
            text=f"{len(compatibles)} dirección(es) compatible(s)",
            text_color="#22c55e"
        )

    else:
        selector_i2c.configure(
            values=["Sin dispositivos"]
        )

        selector_i2c.set("Sin dispositivos")

        estado_i2c.configure(
            text="No se encontraron direcciones PCF8574",
            text_color="#ef4444"
        )


def seleccionar_pcf():

    global direccion_pcf

    try:
        direccion = int(selector_i2c.get(), 16)
    except ValueError:
        registrar("Seleccione una dirección válida")
        return

    if 0x20 <= direccion <= 0x27:
        comando = 0x80 + direccion - 0x20

    elif 0x38 <= direccion <= 0x3F:
        comando = 0x88 + direccion - 0x38

    else:
        return

    direccion_pcf = None
    limpiar_indicadores_pcf()

    enviar_comando(comando)


def procesar_pcf(respuesta):

    global direccion_pcf, valor_pcf

    partes = respuesta.split()

    if len(partes) != 4:
        raise ValueError(f"Respuesta PCF inválida: {respuesta}")

    if len(indicadores_pcf) != 8 or len(indicadores_latch) != 8:
        raise ValueError("No se crearon los ocho indicadores PCF")

    direccion_pcf = int(partes[1], 16)
    valor_pcf = int(partes[2], 16)
    lectura = int(partes[3], 16)

    estado_i2c.configure(
        text=f"Dispositivo 0x{direccion_pcf:02X} conectado",
        text_color="#22c55e"
    )

    for i in range(8):

        nivel = (lectura >> i) & 1
        latch = (valor_pcf >> i) & 1

        indicadores_pcf[i].configure(
            text="HIGH (1)" if nivel else "LOW (0)",
            text_color="#22c55e" if nivel else "#ef4444"
        )

        indicadores_latch[i].configure(
            text=f"Salida: {latch}",
            text_color="gray"
        )

    valor_hex.configure(
        text=f"HEX: 0x{lectura:02X}"
    )

    valor_bin.configure(
        text=f"BIN: {lectura:08b}"
    )


def comando_pcf(comando):

    if direccion_pcf is None:
        registrar("Primero seleccione un PCF8574")
        return None

    return enviar_comando(comando)


def escribir_byte():

    if direccion_pcf is None:
        registrar("Primero seleccione un PCF8574")
        return

    try:
        dato = int(entrada_byte.get(), 16)

        if not 0 <= dato <= 255:
            raise ValueError

    except ValueError:
        registrar("Ingrese un hexadecimal entre 00 y FF")
        return

    if dato == 0xFF:
        comando_pcf("J")
        return

    if dato == 0x00:
        comando_pcf("K")
        return

    # Actualizacion secuencial de los ocho bits

    for i in range(8):

        nivel = (dato >> i) & 1

        comando = (0x90 if nivel else 0x98) + i

        respuesta = comando_pcf(comando)

        if not respuesta or not respuesta.startswith("PCF "):
            break


# ==========================================
# VENTANA PRINCIPAL
# ==========================================

ventana = ctk.CTk()

ventana.title("Estación de control STM32")
ventana.geometry("1100x700")
ventana.minsize(800, 500)

ventana.grid_columnconfigure(0, weight=1)
ventana.grid_rowconfigure(2, weight=1)


# ==========================================
# ENCABEZADO
# ==========================================

encabezado = ctk.CTkFrame(
    ventana, fg_color="transparent"
)

encabezado.grid(
    row=0, column=0, sticky="ew",
    padx=10, pady=(3, 0)
)

ctk.CTkLabel(
    encabezado,
    text="Estación de adquisición y control",
    font=("Arial", 20, "bold")
).pack()

ctk.CTkLabel(
    encabezado,
    text="STM32F411CEU6",
    font=("Arial", 12)
).pack()


# ==========================================
# PANEL USB
# ==========================================

panel_usb = ctk.CTkFrame(ventana)

panel_usb.grid(
    row=1, column=0, sticky="ew",
    padx=15, pady=5
)

ctk.CTkLabel(
    panel_usb,
    text="Comunicación USB CDC",
    font=("Arial", 14, "bold")
).pack(side="left", padx=10)

fila_usb = ctk.CTkFrame(
    panel_usb, fg_color="transparent"
)
fila_usb.pack(side="left", expand=True, pady=4)

selector_com = ctk.CTkComboBox(
    fila_usb,
    values=["Sin puertos"],
    width=120,
    state="readonly"
)
selector_com.pack(side="left", padx=5)

boton_actualizar = ctk.CTkButton(
    fila_usb,
    text="Actualizar",
    width=110,
    command=actualizar_puertos
)
boton_actualizar.pack(side="left", padx=5)

boton_conectar = ctk.CTkButton(
    fila_usb,
    text="Conectar",
    width=110,
    fg_color="#15803d",
    command=conectar
)
boton_conectar.pack(side="left", padx=5)

boton_desconectar = ctk.CTkButton(
    fila_usb,
    text="Desconectar",
    width=110,
    fg_color="#b91c1c",
    state="disabled",
    command=desconectar
)
boton_desconectar.pack(side="left", padx=5)

estado = ctk.CTkLabel(
    panel_usb,
    text="Sistema desconectado",
    text_color="#ef4444"
)
estado.pack(side="right", padx=10, pady=4)


# ==========================================
# PESTAÑAS
# ==========================================

pestanas = ctk.CTkTabview(
    ventana, corner_radius=10
)

pestanas.grid(
    row=2, column=0, sticky="nsew",
    padx=15, pady=5
)

for nombre in ["GPIO", "I2C", "PWM", "ADC", "FFT"]:
    pestanas.add(nombre)

pestanas.set("GPIO")


# ==========================================
# PESTAÑA GPIO
# ==========================================

tab_gpio = pestanas.tab("GPIO")

tab_gpio.grid_columnconfigure(0, weight=1)
tab_gpio.grid_rowconfigure(0, weight=1)

panel_gpio = ctk.CTkScrollableFrame(
    tab_gpio, fg_color="transparent"
)

panel_gpio.grid(
    row=0, column=0, sticky="nsew"
)

ctk.CTkLabel(
    panel_gpio,
    text="Salidas digitales GPIO",
    font=("Arial", 20, "bold")
).pack(pady=5)

fila_gpio = ctk.CTkFrame(
    panel_gpio, fg_color="transparent"
)
fila_gpio.pack(fill="x", padx=10, pady=5)


def crear_panel_led(nombre, comandos):

    panel = ctk.CTkFrame(fila_gpio)

    panel.pack(
        side="left",
        expand=True,
        fill="both",
        padx=5
    )

    ctk.CTkLabel(
        panel,
        text=nombre,
        font=("Arial", 18, "bold")
    ).pack(pady=5)

    indicador = ctk.CTkLabel(
        panel,
        text="--",
        text_color="gray",
        font=("Arial", 15, "bold")
    )
    indicador.pack(pady=5)

    for texto, comando in zip(
        ["Encender", "Apagar", "Toggle"],
        comandos
    ):
        ctk.CTkButton(
            panel,
            text=texto,
            fg_color=(
                "#7c3aed" if texto == "Toggle"
                else "#1f6aa5"
            ),
            command=lambda c=comando: enviar_comando(c)
        ).pack(pady=3)

    return indicador


indicador1 = crear_panel_led(
    "LED 1 - PB0", ["A", "B", "E"]
)

indicador2 = crear_panel_led(
    "LED 2 - PB1", ["C", "D", "F"]
)

ctk.CTkButton(
    panel_gpio,
    text="Consultar estado GPIO",
    width=220,
    command=lambda: enviar_comando("G")
).pack(pady=10)


# ==========================================
# PESTAÑA I2C
# ==========================================

tab_i2c = pestanas.tab("I2C")

tab_i2c.grid_columnconfigure(0, weight=1)
tab_i2c.grid_rowconfigure(0, weight=1)

panel_i2c = ctk.CTkScrollableFrame(
    tab_i2c, fg_color="transparent"
)

panel_i2c.grid(
    row=0, column=0, sticky="nsew"
)

ctk.CTkLabel(
    panel_i2c,
    text="Expansores de puertos PCF8574",
    font=("Arial", 18, "bold"), height=24
).pack(pady=1)

ctk.CTkLabel(
    panel_i2c,
    text="I2C1 | SCL: PB6 | SDA: PB7 | 100 kHz",
    text_color="gray", height=20
).pack()

fila_i2c = ctk.CTkFrame(panel_i2c)
fila_i2c.pack(fill="x", padx=5, pady=2)

ctk.CTkButton(
    fila_i2c,
    text="Escanear I2C",
    width=120,
    command=escanear_i2c
).pack(side="left", padx=5, pady=2)

selector_i2c = ctk.CTkComboBox(
    fila_i2c,
    values=["Sin dispositivos"],
    width=145,
    state="readonly"
)
selector_i2c.pack(side="left", padx=5)

ctk.CTkButton(
    fila_i2c,
    text="Seleccionar",
    width=110,
    command=seleccionar_pcf
).pack(side="left", padx=5)

ctk.CTkButton(
    fila_i2c,
    text="Leer puertos",
    width=110,
    command=lambda: comando_pcf("I")
).pack(side="left", padx=5)

auto_i2c = ctk.BooleanVar(value=False)
ctk.CTkCheckBox(panel_i2c, text="Lectura automática (250 ms)",
                variable=auto_i2c, height=22).pack(pady=1)
ctk.CTkLabel(panel_i2c, text="0x21: P0 encender | P1 apagar | P2 invertir (entradas protegidas)",
             text_color="gray", height=20).pack(pady=0)

estado_i2c = ctk.CTkLabel(
    panel_i2c,
    text="Sin dispositivo seleccionado",
    text_color="gray"
)
estado_i2c.configure(height=20)
estado_i2c.pack(pady=0)


# ==========================================
# CONTROL INDIVIDUAL P0 - P7
# ==========================================

panel_pines = ctk.CTkFrame(
    panel_i2c, fg_color="transparent"
)

panel_pines.pack(
    fill="x", padx=5, pady=2
)

for columna in range(4):
    panel_pines.grid_columnconfigure(
        columna, weight=1
    )

for i in range(8):

    tarjeta = ctk.CTkFrame(panel_pines)

    tarjeta.grid(
        row=i // 4,
        column=i % 4,
        sticky="nsew",
        padx=4,
        pady=2
    )

    ctk.CTkLabel(
        tarjeta,
        text=f"P{i}",
        font=("Arial", 15, "bold"), height=20
    ).pack(pady=(2, 0))

    indicador = ctk.CTkLabel(
        tarjeta,
        text="--",
        text_color="gray",
        font=("Arial", 13, "bold"), height=20
    )
    indicador.pack()

    indicadores_pcf.append(indicador)

    latch = ctk.CTkLabel(
        tarjeta,
        text="Salida: --",
        text_color="gray", height=18
    )
    latch.pack()
    indicadores_latch.append(latch)

    fila = ctk.CTkFrame(
        tarjeta, fg_color="transparent"
    )
    fila.pack(pady=(1, 3))

    ctk.CTkButton(
        fila,
        text="1",
        width=32, height=24,
        fg_color="#15803d",
        command=lambda n=i: comando_pcf(0x90 + n)
    ).pack(side="left", padx=2)

    ctk.CTkButton(
        fila,
        text="0",
        width=32, height=24,
        fg_color="#b91c1c",
        command=lambda n=i: comando_pcf(0x98 + n)
    ).pack(side="left", padx=2)

    ctk.CTkButton(
        fila,
        text="Toggle",
        width=58, height=24,
        fg_color="#7c3aed",
        command=lambda n=i: comando_pcf(0xA0 + n)
    ).pack(side="left", padx=2)


# ==========================================
# CONTROL DE BYTE COMPLETO
# ==========================================

panel_byte = ctk.CTkFrame(panel_i2c)

panel_byte.pack(
    fill="x", padx=5, pady=2
)

ctk.CTkLabel(
    panel_byte,
    text="Control de byte",
    font=("Arial", 15, "bold"), height=20
).pack(pady=1)

fila_byte = ctk.CTkFrame(
    panel_byte, fg_color="transparent"
)
fila_byte.pack(pady=1)

ctk.CTkButton(
    fila_byte,
    text="Todos en 1",
    width=105,
    command=lambda: comando_pcf("J")
).pack(side="left", padx=4)

ctk.CTkButton(
    fila_byte,
    text="Todos en 0",
    width=105,
    command=lambda: comando_pcf("K")
).pack(side="left", padx=4)

entrada_byte = ctk.CTkEntry(
    fila_byte,
    width=75,
    placeholder_text="00 - FF"
)
entrada_byte.pack(side="left", padx=4)

ctk.CTkButton(
    fila_byte,
    text="Escribir HEX",
    width=105,
    command=escribir_byte
).pack(side="left", padx=4)

fila_valores = ctk.CTkFrame(
    panel_byte, fg_color="transparent"
)
fila_valores.pack(pady=1)

valor_hex = ctk.CTkLabel(
    fila_valores,
    text="HEX: --",
    font=("Consolas", 16, "bold")
)
valor_hex.pack(side="left", padx=15)

valor_bin = ctk.CTkLabel(
    fila_valores,
    text="BIN: --------",
    font=("Consolas", 16, "bold")
)
valor_bin.pack(side="left", padx=15)


# ==========================================
# PESTAÑAS PWM, ADC Y FFT
# ==========================================

# ==========================================
# CONTROL PWM
# ==========================================
frecuencias_pwm = list(range(100, 1000, 100)) + list(range(1000, 10001, 1000))

def procesar_respuesta_pwm(respuesta):
    _, frecuencia, d1, d2 = respuesta.split()
    frecuencia, d1, d2 = map(int, (frecuencia, d1, d2))
    if frecuencia <= 0 or not all(0 <= d <= 100 for d in (d1, d2)):
        raise ValueError("Respuesta PWM fuera de rango")
    graficar_pwm(frecuencia, d1, d2)
    selector_f_adc.set(str(min(frecuencias_pwm, key=lambda f: abs(f-frecuencia))))
    slider_d_adc.set(d1)
    etiqueta_d_adc.configure(text=f"{d1}%")
    selector_f_fft.set(str(min(frecuencias_pwm, key=lambda f: abs(f-frecuencia))))
    slider_d_fft.set(d1)
    etiqueta_d_fft.configure(text=f"{d1}%")
    estado_pwm.configure(text=f"Frecuencia configurada: {frecuencia} Hz | CH1: {d1}% | CH2: {d2}%")
    selector_pwm.set(str(min(frecuencias_pwm, key=lambda f: abs(f-frecuencia))))
    for slider, etiqueta, duty in zip(sliders_pwm, etiquetas_pwm, (d1, d2)):
        slider.set(duty)
        etiqueta.configure(text=f"{duty}%")

def aplicar_frecuencia():
    f = int(selector_pwm.get())
    comando = 0xA8 + (f // 100 - 1) if f < 1000 else 0xB2 + (f // 1000 - 1)
    enviar_comando(comando)

def aplicar_duty(canal):
    duty = round(sliders_pwm[canal].get() / 5)
    enviar_comando((0xC0 if canal == 0 else 0xD5) + duty)

tab_pwm = pestanas.tab("PWM")
tab_pwm.grid_columnconfigure(0, weight=1)
tab_pwm.grid_rowconfigure(0, weight=1)
panel_pwm = ctk.CTkScrollableFrame(tab_pwm, fg_color="transparent")
panel_pwm.grid(row=0, column=0, sticky="nsew")
ctk.CTkLabel(panel_pwm, text="Control PWM - TIM3", font=("Arial", 16, "bold")).pack(pady=0)
fila_pwm = ctk.CTkFrame(panel_pwm)
fila_pwm.pack(fill="x", padx=5, pady=1)
ctk.CTkLabel(fila_pwm, text="Frecuencia (Hz)").pack(side="left", padx=6)
selector_pwm = ctk.CTkComboBox(fila_pwm, values=[str(f) for f in frecuencias_pwm], state="readonly", width=100)
selector_pwm.set("1000")
selector_pwm.pack(side="left", padx=5, pady=5)
ctk.CTkButton(fila_pwm, text="Aplicar", width=90, command=aplicar_frecuencia).pack(side="left", padx=5)
ctk.CTkButton(fila_pwm, text="Consultar PWM", width=120, command=lambda: enviar_comando("M")).pack(side="left", padx=5)
estado_pwm = ctk.CTkLabel(panel_pwm, text="PWM sin consultar")
estado_pwm.pack(pady=2)
sliders_pwm = []
etiquetas_pwm = []
for canal in range(2):
    fila = ctk.CTkFrame(panel_pwm)
    fila.pack(fill="x", padx=5, pady=1)
    ctk.CTkLabel(fila, text=f"CH{canal+1} - PA{canal+6}", width=100).pack(side="left", padx=5)
    etiqueta = ctk.CTkLabel(fila, text="0%", width=50)
    etiqueta.pack(side="left")
    slider = ctk.CTkSlider(fila, from_=0, to=100, number_of_steps=20, command=lambda v, e=etiqueta: e.configure(text=f"{v:.0f}%"))
    slider.set(0)
    slider.pack(side="left", fill="x", expand=True, padx=5, pady=3)
    ctk.CTkButton(fila, text="Aplicar", width=90, command=lambda n=canal: aplicar_duty(n)).pack(side="left", padx=5)
    sliders_pwm.append(slider)
    etiquetas_pwm.append(etiqueta)

# Graficas de los valores confirmados por el STM32.
# Son reconstrucciones ideales, no mediciones del ADC.
ctk.CTkLabel(panel_pwm, text="PWM ideal calculado a partir de los valores confirmados (no medido)", font=("Arial", 12)).pack(pady=(2, 0))
figura_pwm = Figure(figsize=(8, 2.2), dpi=100, facecolor="#242424")
ejes_pwm = figura_pwm.subplots(1, 2)
figura_pwm.subplots_adjust(left=0.09, right=0.98, bottom=0.25, top=0.84, wspace=0.34)
canvas_pwm = FigureCanvasTkAgg(figura_pwm, master=panel_pwm)
canvas_pwm.get_tk_widget().configure(bg="#242424", highlightthickness=0, height=210)
canvas_pwm.get_tk_widget().pack(fill="x", padx=5, pady=(0, 4))

def graficar_pwm(frecuencia, d1=0, d2=0):
    for i, (ax, duty, color) in enumerate(zip(ejes_pwm, (d1, d2), ("#60a5fa", "#4ade80"))):
        ax.clear()
        ax.set_facecolor("#202020")
        ax.tick_params(colors="#dddddd", labelsize=8)
        for borde in ax.spines.values():
            borde.set_color("#777777")
        ax.set_ylim(-0.35, 3.65)
        ax.set_yticks([0, 3.3])
        ax.set_ylabel("V", color="#dddddd", fontsize=8)
        ax.set_xlabel("Tiempo (ms)", color="#dddddd", fontsize=8)
        ax.grid(True, alpha=0.2)
        ax.set_title(f"CH{i+1} - PA{i+6}" + (f" | {duty}%" if frecuencia else ""), color=color, fontsize=10)
        if frecuencia is None:
            ax.set_xlim(0, 3)
            ax.text(0.5, 0.5, "Consulte PWM", transform=ax.transAxes, ha="center", color="#dddddd")
        else:
            periodo = 1000.0 / frecuencia
            x, y = [], []
            for k in range(3):
                inicio, fin = k * periodo, (k + 1) * periodo
                if duty in (0, 100):
                    x.extend([inicio, fin]); y.extend([3.3 if duty else 0] * 2)
                else:
                    corte = inicio + periodo * duty / 100
                    x.extend([inicio, corte, corte, fin]); y.extend([3.3, 3.3, 0, 0])
            ax.plot(x, y, color=color, linewidth=1.8)
            ax.set_xlim(0, 3 * periodo)
        ax.xaxis.set_major_locator(MaxNLocator(4))
    canvas_pwm.draw_idle()

graficar_pwm(None)

# ADC: bloques binarios de 1024 pares uint16 little-endian
ADC_FS = 10000
ADC_FS_BLOQUE = 10000
FRECUENCIAS_ADC = [1000, 2000, 5000, 10000, 20000]
ADC_N = 1024
adc_activo = False
adc_job = None
adc_ultimo = None
adc_pwm_job = None
adc_pendiente = False
adc_rx = bytearray()
adc_poll_job = None
adc_plazo = 0.0

def aplicar_fs_adc(respuesta):
    global ADC_FS, adc_ultimo
    if not respuesta or not respuesta.startswith("ADC FS "):
        return False
    fs = int(respuesta.split()[2])
    if fs not in FRECUENCIAS_ADC:
        return False
    ADC_FS = fs
    adc_ultimo = None
    selector_fs_adc.set(str(fs))
    selector_fs_fft.set(str(fs))
    titulo_fft.configure(text=f"FFT de muestras reales | {fs/1000:g} kHz | N = 1024")
    info_fft.configure(text=f"Resolución: {fs/ADC_N:.4f} Hz | Nyquist: {fs/2:g} Hz | Magnitud unilateral en V pico")
    estado_adc.configure(text="Frecuencia confirmada | Esperando muestras")
    estado_fft.configure(text="Esperando nuevo bloque")
    for linea in [*lineas_adc, linea_t_fft, linea_f_fft, marcadores_fft]:
        linea.set_data([], [])
    for etiqueta in estadisticas_adc:
        etiqueta.configure(text="Sin muestras")
    canvas_adc.draw_idle()
    canvas_fft.draw_idle()
    return True


def consultar_fs_adc():
    aplicar_fs_adc(enviar_comando("Q"))


def cambiar_fs_adc(valor):
    if aplicar_fs_adc(enviar_comando(0xEA + FRECUENCIAS_ADC.index(int(valor)))):
        if not adc_activo:
            captura_unica()
    else:
        selector_fs_adc.set(str(ADC_FS))
        selector_fs_fft.set(str(ADC_FS))


def cancelar_pwm_adc():
    global adc_pwm_job
    if adc_pwm_job is not None:
        ventana.after_cancel(adc_pwm_job)
        adc_pwm_job = None


def enviar_duty_adc():
    global adc_pwm_job
    adc_pwm_job = None
    if stm32 is None or not stm32.is_open:
        return
    respuesta = enviar_comando(0xC0 + round(slider_d_adc.get() / 5))
    if respuesta and respuesta.startswith("PWM ") and not adc_activo:
        captura_unica()


def mover_duty_adc(valor):
    global adc_pwm_job
    etiqueta_d_adc.configure(text=f"{valor:.0f}%")
    cancelar_pwm_adc()
    adc_pwm_job = ventana.after(120, enviar_duty_adc)


def cambiar_frecuencia_adc(valor):
    cancelar_pwm_adc()
    f = int(valor)
    comando = 0xA8 + (f // 100 - 1) if f < 1000 else 0xB2 + (f // 1000 - 1)
    respuesta = enviar_comando(comando)
    if respuesta and respuesta.startswith("PWM ") and not adc_activo:
        captura_unica()


def detener_adc():
    global adc_activo, adc_job
    adc_activo = False
    if adc_job is not None:
        ventana.after_cancel(adc_job)
        adc_job = None
    estado_adc.configure(text="Adquisición detenida")
    estado_fft.configure(text="Adquisición detenida | Último bloque conservado")

def cancelar_recepcion_adc():
    global adc_pendiente, adc_poll_job
    if adc_poll_job is not None:
        ventana.after_cancel(adc_poll_job)
        adc_poll_job = None
    adc_pendiente = False
    adc_rx.clear()


def mostrar_adc():
    if adc_ultimo is None:
        return
    t = np.arange(ADC_N) * 1000 / ADC_FS_BLOQUE
    for i in range(2):
        v = adc_ultimo[:, i]
        lineas_adc[i].set_data(t, v)
        ejes_adc[i].set_xlim(0, min(float(ventana_adc.get()), ADC_N * 1000 / ADC_FS_BLOQUE))
        bruto = round(v[-1] * 4095 / 3.3)
        estadisticas_adc[i].configure(text=f"PA{i} | ADC último: {bruto} / 4095 | {v[-1]:.3f} V | Mín: {v.min():.3f} V | Máx: {v.max():.3f} V | Media: {v.mean():.3f} V | RMS: {np.sqrt(np.mean(v*v)):.3f} V")
    canvas_adc.draw_idle()


def refrescar_pestana(*args):
    if pestanas.get() == "ADC":
        mostrar_adc()
    elif pestanas.get() == "FFT":
        actualizar_fft()


def recibir_adc():
    global adc_poll_job, adc_pendiente, adc_ultimo, ADC_FS_BLOQUE, adc_job
    adc_poll_job = None
    if not adc_pendiente:
        return
    try:
        disponibles = min(stm32.in_waiting, ADC_N * 4 - len(adc_rx))
        if disponibles:
            adc_rx.extend(stm32.read(disponibles))
        if len(adc_rx) < ADC_N * 4:
            if time.monotonic() >= adc_plazo:
                raise ValueError("Tiempo de espera ADC agotado")
            adc_poll_job = ventana.after(10, recibir_adc)
            return
        muestras = np.frombuffer(bytes(adc_rx), dtype="<u2").reshape(ADC_N, 2)
        if np.any(muestras > 4095):
            raise ValueError("Muestras ADC fuera de rango")
        adc_pendiente = False
        ADC_FS_BLOQUE = ADC_FS
        adc_ultimo = muestras.astype(float) * (3.3 / 4095)
        refrescar_pestana()
        estado_adc.configure(text=f"1024 muestras/canal recibidas | {ADC_FS/1000:g} kHz/canal")
        if not adc_activo:
            registrar("TX: N | RX: 4096 bytes ADC")
        else:
            adc_job = ventana.after(60, capturar_adc)
    except (serial.SerialException, OSError, ValueError) as error:
        registrar(f"Error ADC: {error}")
        desconectar()


def finalizar_recepcion_adc():
    # Solo al enviar otro comando: terminar la respuesta binaria en curso.
    global adc_poll_job
    if adc_poll_job is not None:
        ventana.after_cancel(adc_poll_job)
        adc_poll_job = None
    anterior = stm32.timeout
    try:
        stm32.timeout = max(0.05, adc_plazo - time.monotonic())
        adc_rx.extend(stm32.read(ADC_N * 4 - len(adc_rx)))
    finally:
        stm32.timeout = anterior
    recibir_adc()
    if adc_pendiente:
        desconectar()


def capturar_adc():
    global adc_job, adc_pendiente, adc_plazo, adc_poll_job
    adc_job = None
    if adc_pendiente:
        return
    if stm32 is None or not stm32.is_open:
        detener_adc()
        registrar("Primero conecte el STM32")
        return
    try:
        adc_rx.clear()
        stm32.write(b"N")
        adc_pendiente = True
        adc_plazo = time.monotonic() + max(1.5, 3 * ADC_N / ADC_FS + 0.8)
        adc_poll_job = ventana.after(10, recibir_adc)
    except (serial.SerialException, OSError) as error:
        registrar(f"Error ADC: {error}")
        desconectar()

def iniciar_adc():
    global adc_activo
    if adc_activo:
        return
    adc_activo = True
    capturar_adc()

def captura_unica():
    detener_adc()
    capturar_adc()

tab_adc = pestanas.tab("ADC")
tab_adc.grid_columnconfigure(0, weight=1)
tab_adc.grid_rowconfigure(0, weight=1)
panel_adc = ctk.CTkScrollableFrame(tab_adc, fg_color="transparent")
panel_adc.grid(row=0, column=0, sticky="nsew", padx=4, pady=(8, 4))
ctk.CTkLabel(panel_adc, text="Adquisición ADC real | PA0 y PA1", font=("Arial", 16, "bold")).pack(pady=(8, 4))
fila_adc = ctk.CTkFrame(panel_adc)
fila_adc.pack(fill="x", pady=3)
for texto, funcion in [("Iniciar", iniciar_adc), ("Detener", detener_adc), ("Captura única", captura_unica)]:
    ctk.CTkButton(fila_adc, text=texto, width=105, command=funcion).pack(side="left", padx=4, pady=4)
ctk.CTkLabel(fila_adc, text="Ventana (ms)").pack(side="left", padx=4)
ventana_adc = ctk.CTkComboBox(fila_adc, values=["10", "20", "40", "100", "102.4"], width=85, state="readonly", command=lambda _: mostrar_adc())
ventana_adc.set("40")
ventana_adc.pack(side="left", padx=4)
ctk.CTkLabel(fila_adc, text="Fs ADC (Hz)").pack(side="left", padx=4)
selector_fs_adc = ctk.CTkComboBox(fila_adc, values=list(map(str, FRECUENCIAS_ADC)), width=90, state="readonly", command=cambiar_fs_adc)
selector_fs_adc.set("10000")
selector_fs_adc.pack(side="left", padx=4)
fila_control_adc = ctk.CTkFrame(panel_adc)
fila_control_adc.pack(fill="x", pady=3)
ctk.CTkLabel(fila_control_adc, text="PWM CH1 - PA6 | Hz").pack(side="left", padx=5)
selector_f_adc = ctk.CTkComboBox(fila_control_adc, values=[str(f) for f in frecuencias_pwm], width=85, state="readonly", command=cambiar_frecuencia_adc)
selector_f_adc.set("1000")
selector_f_adc.pack(side="left", padx=4, pady=4)
ctk.CTkLabel(fila_control_adc, text="Duty").pack(side="left", padx=5)
slider_d_adc = ctk.CTkSlider(fila_control_adc, from_=0, to=100, number_of_steps=20, command=mover_duty_adc)
slider_d_adc.set(0)
slider_d_adc.pack(side="left", fill="x", expand=True, padx=5)
etiqueta_d_adc = ctk.CTkLabel(fila_control_adc, text="0%", width=48)
etiqueta_d_adc.pack(side="left", padx=5)
estado_adc = ctk.CTkLabel(panel_adc, text="Sin muestras")
estado_adc.pack()
figura_adc = Figure(figsize=(8, 3.6), dpi=100, facecolor="#242424")
ejes_adc = figura_adc.subplots(2, 1)
figura_adc.subplots_adjust(left=.10, right=.97, bottom=.13, top=.90, hspace=.65)
lineas_adc = []
for i, ax in enumerate(ejes_adc):
    color = ("#60a5fa", "#4ade80")[i]
    ax.set_facecolor("#202020")
    ax.tick_params(colors="#dddddd", labelsize=8)
    ax.set_title(("PA0 - Potenciómetro", "PA1 - Entrada analógica")[i], color=color, fontsize=10)
    ax.set_ylabel("V", color="#dddddd")
    ax.set_xlabel("Tiempo (ms)", color="#dddddd", fontsize=8)
    ax.set_ylim(-.15, 3.45)
    ax.set_xlim(0, 40)
    ax.grid(alpha=.25)
    lineas_adc.append(ax.plot([], [], color=color, linewidth=1.2)[0])
canvas_adc = FigureCanvasTkAgg(figura_adc, master=panel_adc)
canvas_adc.get_tk_widget().configure(height=340, highlightthickness=0)
canvas_adc.get_tk_widget().pack(fill="x", padx=4)
estadisticas_adc = []
for i in range(2):
    etiqueta = ctk.CTkLabel(panel_adc, text=f"PA{i}: sin muestras")
    etiqueta.pack()
    estadisticas_adc.append(etiqueta)
# ==========================================
# ANALISIS ESPECTRAL FFT
# ==========================================

def calcular_espectro(v, quitar_dc=True, hann=True):
    x = np.asarray(v, dtype=float).copy()
    if quitar_dc:
        x -= x.mean()
    w = np.hanning(len(x)) if hann else np.ones(len(x))
    magnitud = np.abs(np.fft.rfft(x * w)) / w.sum()
    magnitud[1:-1] *= 2
    return np.fft.rfftfreq(len(x), 1 / ADC_FS_BLOQUE), magnitud


def estimar_pico(f, a, k):
    # Interpolación parabólica sobre la magnitud logarítmica.
    if 0 < k < len(a) - 1 and np.all(a[k-1:k+2] > 0):
        y0, y1, y2 = np.log(a[k-1:k+2])
        den = y0 - 2*y1 + y2
        if den < -1e-12:
            d = float(np.clip(0.5*(y0-y2)/den, -0.5, 0.5))
            return f[k] + d*(f[1]-f[0]), float(np.exp(y1-0.25*(y0-y2)*d))
    return f[k], a[k]


def actualizar_fft(*args):
    eje_f_fft.set_xlim(0, min(float(limite_fft.get()), ADC_FS/2))
    if adc_ultimo is None:
        canvas_fft.draw_idle()
        return
    canal = int(selector_canal_fft.get()[2])
    v = adc_ultimo[:, canal]
    hann = ventana_fft.get() == "Hann"
    f, ac = calcular_espectro(v, True, hann)
    # La detección AC siempre excluye la media, incluso al mostrar DC.
    _, a = calcular_espectro(v, dc_fft.get(), hann)
    linea_t_fft.set_data(np.arange(len(v)) * 1000 / ADC_FS_BLOQUE, v)
    linea_f_fft.set_data(f, a)
    eje_t_fft.set_xlim(0, len(v)*1000/ADC_FS_BLOQUE)
    limite = min(float(limite_fft.get()), ADC_FS_BLOQUE/2)
    eje_f_fft.set_xlim(0, limite)
    eje_f_fft.set_ylim(0, max(0.01, float(a[f <= limite].max()) * 1.25))
    k = int(np.argmax(ac[1:]) + 1)
    fp, ap = estimar_pico(f, ac, k)
    if ac[k] < 0.005:
        dominante = f"AC pequeña: {ac[k]*1000:.2f} mV pico (bin {f[k]:.2f} Hz)"
    else:
        dominante = f"Pico AC estimado: {fp:.2f} Hz | {ap:.3f} V pico"
    estado_fft.configure(text=f"PA{canal} | {dominante} | DC: {v.mean():.3f} V")
    # Marcar únicamente máximos locales visibles de la señal AC.
    candidatos = np.where((ac[1:-1] > ac[:-2]) & (ac[1:-1] >= ac[2:]))[0] + 1
    candidatos = [i for i in candidatos if f[i] <= limite and ac[i] >= max(0.005, ac[k]*0.04)]
    candidatos = sorted(candidatos, key=lambda i: ac[i], reverse=True)[:5]
    marcadores_fft.set_data(f[candidatos], a[candidatos])
    canvas_fft.draw_idle()


def mover_duty_fft(valor):
    slider_d_adc.set(valor)
    mover_duty_adc(valor)
    etiqueta_d_fft.configure(text=f"{valor:.0f}%")


tab_fft = pestanas.tab("FFT")
tab_fft.grid_columnconfigure(0, weight=1)
tab_fft.grid_rowconfigure(0, weight=1)
panel_fft = ctk.CTkScrollableFrame(tab_fft, fg_color="transparent")
panel_fft.grid(row=0, column=0, sticky="nsew", padx=4, pady=(8, 4))
titulo_fft = ctk.CTkLabel(panel_fft, text="FFT de muestras reales | 10 kHz | N = 1024", font=("Arial", 16, "bold"))
titulo_fft.pack(pady=(8, 4))
fila_fft = ctk.CTkFrame(panel_fft)
fila_fft.pack(fill="x", pady=3)
for texto, funcion in [("Iniciar", iniciar_adc), ("Detener", detener_adc), ("Captura única", captura_unica)]:
    ctk.CTkButton(fila_fft, text=texto, width=100, command=funcion).pack(side="left", padx=4, pady=4)
selector_canal_fft = ctk.CTkComboBox(fila_fft, values=["PA0", "PA1"], width=80, state="readonly", command=actualizar_fft)
selector_canal_fft.set("PA1")
selector_canal_fft.pack(side="left", padx=4)
ventana_fft = ctk.CTkComboBox(fila_fft, values=["Hann", "Rectangular"], width=110, state="readonly", command=actualizar_fft)
ventana_fft.set("Hann")
ventana_fft.pack(side="left", padx=4)
dc_fft = ctk.CTkCheckBox(fila_fft, text="Quitar DC", command=actualizar_fft)
dc_fft.select()
dc_fft.pack(side="left", padx=4)
ctk.CTkLabel(fila_fft, text="Fs ADC (Hz)").pack(side="left", padx=4)
selector_fs_fft = ctk.CTkComboBox(fila_fft, values=list(map(str, FRECUENCIAS_ADC)), width=90, state="readonly", command=cambiar_fs_adc)
selector_fs_fft.set("10000")
selector_fs_fft.pack(side="left", padx=4)
fila_pwm_fft = ctk.CTkFrame(panel_fft)
fila_pwm_fft.pack(fill="x", pady=3)
ctk.CTkLabel(fila_pwm_fft, text="PWM CH1 | Hz").pack(side="left", padx=4)
selector_f_fft = ctk.CTkComboBox(fila_pwm_fft, values=[str(f) for f in frecuencias_pwm], width=85, state="readonly", command=cambiar_frecuencia_adc)
selector_f_fft.set("1000")
selector_f_fft.pack(side="left", padx=4, pady=4)
ctk.CTkLabel(fila_pwm_fft, text="Duty").pack(side="left", padx=4)
slider_d_fft = ctk.CTkSlider(fila_pwm_fft, from_=0, to=100, number_of_steps=20, command=mover_duty_fft)
slider_d_fft.set(0)
slider_d_fft.pack(side="left", fill="x", expand=True, padx=4)
etiqueta_d_fft = ctk.CTkLabel(fila_pwm_fft, text="0%", width=45)
etiqueta_d_fft.pack(side="left", padx=4)
ctk.CTkLabel(fila_pwm_fft, text="Espectro hasta (Hz)").pack(side="left", padx=4)
limite_fft = ctk.CTkComboBox(fila_pwm_fft, values=["500", "1000", "2000", "5000", "10000"], width=85, state="readonly", command=actualizar_fft)
limite_fft.set("1000")
limite_fft.pack(side="left", padx=4)
estado_fft = ctk.CTkLabel(panel_fft, text="Sin muestras | Resolución: 9.7656 Hz")
estado_fft.pack()
figura_fft = Figure(figsize=(8, 3.5), dpi=100, facecolor="#242424")
eje_t_fft, eje_f_fft = figura_fft.subplots(2, 1)
figura_fft.subplots_adjust(left=.10, right=.97, bottom=.15, top=.90, hspace=.75)
for ax, titulo, xlabel, ylabel in [(eje_t_fft, "Señal adquirida", "Tiempo (ms)", "V"), (eje_f_fft, "Espectro unilateral", "Frecuencia (Hz)", "V pico")]:
    ax.set_facecolor("#202020")
    ax.tick_params(colors="#dddddd", labelsize=8)
    ax.set_title(titulo, color="#dddddd", fontsize=10)
    ax.set_xlabel(xlabel, color="#dddddd", fontsize=8)
    ax.set_ylabel(ylabel, color="#dddddd", fontsize=8)
    ax.grid(alpha=.25)
eje_t_fft.set_xlim(0, 102.4)
eje_t_fft.set_ylim(-.15, 3.45)
eje_f_fft.set_xlim(0, 1000)
eje_f_fft.set_ylim(0, 3.3)
linea_t_fft, = eje_t_fft.plot([], [], color="#60a5fa", linewidth=1.1)
linea_f_fft, = eje_f_fft.plot([], [], color="#4ade80", linewidth=1.2)
marcadores_fft, = eje_f_fft.plot([], [], "o", color="#fbbf24", markersize=4, linestyle="None")
canvas_fft = FigureCanvasTkAgg(figura_fft, master=panel_fft)
canvas_fft.get_tk_widget().configure(height=350, highlightthickness=0)
canvas_fft.get_tk_widget().pack(fill="x", padx=4)
info_fft = ctk.CTkLabel(panel_fft, text="Resolución: 9.7656 Hz | Nyquist: 5000 Hz | Magnitud unilateral en V pico")
info_fft.pack()
pestanas.configure(command=refrescar_pestana)


# ==========================================
# REGISTRO DE COMUNICACION
# ==========================================

panel_registro = ctk.CTkFrame(ventana)

panel_registro.grid(
    row=3, column=0, sticky="ew",
    padx=10, pady=(2, 4)
)

panel_registro.grid_columnconfigure(0, weight=1)

ctk.CTkLabel(
    panel_registro,
    text="Registro de comunicación",
    font=("Arial", 15, "bold")
).grid(
    row=0, column=0,
    sticky="w", padx=10, pady=5
)

ctk.CTkButton(
    panel_registro,
    text="Limpiar registro",
    width=120,
    height=25,
    fg_color="#525252",
    command=limpiar_registro
).grid(
    row=0, column=1,
    sticky="e", padx=10, pady=5
)

registro = ctk.CTkTextbox(
    panel_registro,
    height=85,
    font=("Consolas", 12),
    wrap="word"
)

registro.grid(
    row=1, column=0,
    columnspan=2, sticky="ew",
    padx=10, pady=(0, 10)
)

registro.configure(state="disabled")

# Altura ajustable del registro, sin cambiar la adquisición.
control_altura = ctk.CTkFrame(panel_registro, fg_color="transparent")
control_altura.grid(row=0, column=0, sticky="e", padx=10)
ctk.CTkLabel(control_altura, text="Altura del registro").pack(side="left", padx=5)
slider_registro = ctk.CTkSlider(
    control_altura, from_=45, to=220, number_of_steps=35, width=110,
    command=lambda altura: registro.configure(height=int(altura))
)
slider_registro.set(85)
slider_registro.pack(side="left", padx=5)

# Interceptar la rueda antes de los manejadores globales de CustomTkinter.
# Cada panel desplaza únicamente su propio canvas.
def habilitar_rueda(panel, nombre):
    etiqueta = "RuedaPanel_" + nombre
    canvas = panel._parent_canvas

    def desplazar(evento):
        if not canvas.winfo_ismapped():
            return
        delta = getattr(evento, "delta", 0)
        if getattr(evento, "num", None) == 4:
            pasos = -1
        elif getattr(evento, "num", None) == 5:
            pasos = 1
        elif delta:
            pasos = -int(delta / 120) or (-1 if delta > 0 else 1)
        else:
            return
        canvas.yview_scroll(pasos * 3, "units")
        return "break"

    def etiquetar(widget):
        tags = widget.bindtags()
        if etiqueta not in tags:
            widget.bindtags((etiqueta,) + tags)
        for hijo in widget.winfo_children():
            etiquetar(hijo)

    for evento in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
        ventana.bind_class(etiqueta, evento, desplazar)
    etiquetar(canvas)

for nombre, panel in (("GPIO", panel_gpio), ("I2C", panel_i2c),
                      ("PWM", panel_pwm), ("ADC", panel_adc), ("FFT", panel_fft)):
    habilitar_rueda(panel, nombre)


# ==========================================
# INICIO Y CIERRE
# ==========================================

def cerrar():
    cancelar_pwm_adc()
    detener_adc()

    if stm32 is not None:
        stm32.close()

    ventana.destroy()


ventana.protocol("WM_DELETE_WINDOW", cerrar)

actualizar_puertos()
registrar("Estación de control iniciada")

ventana.after(250, lectura_automatica_i2c)
ventana.mainloop()
