public class EstadoRobot {

    public static void main(String[] args) {

        // ==========================================
        // FASE 1: DECLARACIÓN DE VARIABLES Y TIPOS
        // ==========================================
        String nombreRobot = "Nautilus";
        char alianza = 'R';

        int motoresActivos = 4;
        int tiempoMatchSegundos = 145;

        double velocidadPiesPorSeg = 12.5;
        double voltajeBateria = 12.6;

        boolean estaHabilitado = true;
        boolean eStopPresionado = false;

        int faltasCometidas = 0;
        double puntosPuntuados = 0.0;


        // ==========================================
        // FASE 2: CÁLCULOS ARITMÉTICOS
        // ==========================================
        double velocidadMps = velocidadPiesPorSeg * 0.3048;
        double bateriaPorcentaje = ((voltajeBateria - 10.5) / 2.3) * 100;
        double anguloRadianes = 180.0 * (Math.PI / 180.0);

        int minutosRestantes = tiempoMatchSegundos / 60;
        int segundosRestantesModulo = tiempoMatchSegundos % 60;


        // ==========================================
        // FASE 3: INCREMENTOS Y ACUMULADORES
        // ==========================================
        faltasCometidas++;
        puntosPuntuados += 5.0;


        // ==========================================
        // FASE 4: LÓGICA DE SEGURIDAD DEL ROBOT
        // ==========================================
        boolean bateriaSuficiente = voltajeBateria >= 11.0;
        boolean puedeMoverse = estaHabilitado && bateriaSuficiente && !eStopPresionado;
        boolean sistemaEnAlerta = (voltajeBateria < 11.0) || eStopPresionado;


        // ==========================================
        // SALIDA DE LA DRIVER STATION
        // ==========================================
        System.out.println("========================================");
        System.out.println("   DRIVER STATION TELEMETRY SYSTEM      ");
        System.out.println("========================================");
        System.out.println("Robot: " + nombreRobot + " | Alianza: " + alianza);
        System.out.println("Motores activos: " + motoresActivos);
        System.out.println("Tiempo en cancha: " + minutosRestantes + "m " + segundosRestantesModulo + "s");
        System.out.println("Puntos: " + puntosPuntuados + " | Faltas: " + faltasCometidas);
        System.out.println("----------------------------------------");
        System.out.println("Velocidad: " + velocidadMps + " m/s");
        System.out.println("Batería: " + bateriaPorcentaje + "% (" + voltajeBateria + "V)");
        System.out.println("Ángulo Gyro: " + anguloRadianes + " rad");
        System.out.println("----------------------------------------");
        System.out.println("STATUS SENSORS:");
        System.out.println("[+] ¿Batería suficiente?: " + bateriaSuficiente);
        System.out.println("[+] ¿Puede moverse?: " + puedeMoverse);
        System.out.println("[!] ¿Alerta de sistema?: " + sistemaEnAlerta);
        System.out.println("========================================");
    }
}
