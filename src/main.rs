#![no_std]
#![no_main]

use defmt_rtt as _; // canal de mensajes para el depurador (lo usa panic_probe)
use embedded_hal::digital::{InputPin, OutputPin, PinState};
use embedded_hal::i2c::I2c;
use embedded_io::Write as _;
use panic_probe as _; // si el programa falla, se detiene
use rp235x_hal::fugit::RateExtU32;
use rp235x_hal::gpio::{FunctionI2C, Pin};
use rp235x_hal::{self as hal, entry, pac};
use usb_device::{class_prelude::*, prelude::*};
use usbd_serial::SerialPort;

/// Le indica a la ROM de arranque del RP2350 que acá hay un programa para ejecutar
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

/// Dirección I²C del MPU6050
const MPU6050: u8 = 0x68;

/// Lo que mide el MPU6050, ya convertido a unidades
struct Medicion {
    acel: [f32; 3], // aceleración X, Y, Z en g
    giro: [f32; 3], // velocidad de giro X, Y, Z en °/s
    temp: f32,      // temperatura del chip en °C
}

/// Despierta al MPU6050 (arranca dormido) y activa su filtro contra el ruido
fn despertar_mpu6050(i2c: &mut impl I2c) {
    let _ = i2c.write(MPU6050, &[0x6B, 0x00]); // registro PWR_MGMT_1 = 0: despierto
    let _ = i2c.write(MPU6050, &[0x1A, 0x03]); // registro CONFIG = 3: filtro de ~44 Hz
}

/// Lee los 14 bytes que empiezan en el registro 0x3B:
/// aceleración X Y Z, temperatura y giro X Y Z, cada valor en 2 bytes
fn leer_mpu6050<I: I2c>(i2c: &mut I) -> Result<Medicion, I::Error> {
    let mut d = [0u8; 14];
    i2c.write_read(MPU6050, &[0x3B], &mut d)?;
    let valor = |n: usize| i16::from_be_bytes([d[2 * n], d[2 * n + 1]]) as f32;
    Ok(Medicion {
        acel: [valor(0) / 16384.0, valor(1) / 16384.0, valor(2) / 16384.0], // 16384 = 1 g
        temp: valor(3) / 340.0 + 36.53, // fórmula de la hoja de datos
        giro: [valor(4) / 131.0, valor(5) / 131.0, valor(6) / 131.0], // 131 = 1 °/s
    })
}

#[entry]
fn main() -> ! {
    // --- Arranque: relojes, pines y temporizador ---
    let mut pac = pac::Peripherals::take().unwrap();
    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let clocks = hal::clocks::init_clocks_and_plls(
        12_000_000, // cristal de 12 MHz de la placa
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .ok()
    .unwrap();
    let sio = hal::Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );
    let timer = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    // --- Botón, LED del tren y balizas ---
    let mut boton = pins.gpio17.into_pull_up_input(); // va a GND: suelto = alto, apretado = bajo
    let mut led_tren = pins.gpio14.into_push_pull_output();
    let mut baliza_izq = pins.gpio15.into_push_pull_output();
    let mut baliza_der = pins.gpio16.into_push_pull_output();

    // --- MPU6050 en el bus I²C0: GP4 = SDA, GP5 = SCL ---
    let sda: Pin<_, FunctionI2C, _> = pins.gpio4.reconfigure();
    let scl: Pin<_, FunctionI2C, _> = pins.gpio5.reconfigure();
    let mut i2c = hal::I2C::i2c0(
        pac.I2C0,
        sda,
        scl,
        400_u32.kHz(),
        &mut pac.RESETS,
        &clocks.system_clock,
    );
    despertar_mpu6050(&mut i2c);

    // --- Puerto serie por USB ---
    let usb_bus = UsbBusAllocator::new(hal::usb::UsbBus::new(
        pac.USB,
        pac.USB_DPRAM,
        clocks.usb_clock,
        true,
        &mut pac.RESETS,
    ));
    let mut serial = SerialPort::new(&usb_bus);
    let mut usb = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0x16c0, 0x27dd))
        .strings(&[StringDescriptors::default()
            .manufacturer("Fundacion INVAP")
            .product("Mini Lab MPU6050")
            .serial_number("MINILAB04")])
        .unwrap()
        .max_packet_size_0(64)
        .unwrap()
        .device_class(usbd_serial::USB_CLASS_CDC)
        .build();

    let mut tren_abajo = false;
    let mut boton_antes = false;
    let mut proxima_vuelta = 0u64; // en µs

    loop {
        // El USB hay que atenderlo todo el tiempo: si no, la computadora pierde la placa
        usb.poll(&mut [&mut serial]);

        // Si la computadora manda una 'T', se baja o se sube el tren
        let mut recibido = [0u8; 16];
        if let Ok(n) = serial.read(&mut recibido) {
            if recibido[..n].contains(&b'T') {
                tren_abajo = !tren_abajo;
            }
        }

        // Todo lo demás se hace cada 20 ms (50 veces por segundo)
        let ahora = timer.get_counter().ticks(); // µs desde que arrancó la placa
        if ahora < proxima_vuelta {
            continue;
        }
        proxima_vuelta = ahora + 20_000;

        // Botón: cuenta solo el momento en que se aprieta.
        // Leerlo cada 20 ms alcanza para ignorar los rebotes del contacto.
        let apretado = boton.is_low().unwrap();
        if apretado && !boton_antes {
            tren_abajo = !tren_abajo;
        }
        boton_antes = apretado;
        led_tren.set_state(PinState::from(tren_abajo)).unwrap();

        // Balizas: cada medio segundo se prende una y se apaga la otra
        let izquierda = (ahora / 500_000) % 2 == 0;
        baliza_izq.set_state(PinState::from(izquierda)).unwrap();
        baliza_der.set_state(PinState::from(!izquierda)).unwrap();

        // Solo se envía si hay un programa con el puerto abierto (DTR activo).
        // Si nadie lee, el envío se quedaría esperando y la placa se trabaría.
        if !serial.dtr() {
            continue;
        }
        match leer_mpu6050(&mut i2c) {
            // Línea para el panel: D,tiempo,ax,ay,az,gx,gy,gz,temp,tren,baliza
            Ok(m) => {
                let _ = write!(
                    serial,
                    "D,{},{:.4},{:.4},{:.4},{:.3},{:.3},{:.3},{:.2},{},{}\r\n",
                    ahora,
                    m.acel[0],
                    m.acel[1],
                    m.acel[2],
                    m.giro[0],
                    m.giro[1],
                    m.giro[2],
                    m.temp,
                    tren_abajo as u8,
                    if izquierda { 1 } else { 2 },
                );
            }
            Err(_) => {
                let _ = write!(serial, "ERROR: el MPU6050 no responde\r\n");
                despertar_mpu6050(&mut i2c); // por si se volvió a conectar
            }
        }
    }
}
