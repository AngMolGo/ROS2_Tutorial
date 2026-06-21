
# Serie de ejercicios básicos

Aquí tienes una serie de ejercicios organizados por temas para ayudarte a practicar y avanzar en tu aprendizaje de ROS2. Los ejercicios están diseñados para cubrir nodos, publicadores, suscriptores, servicios, mensajes personalizados, y un ejercicio de networking.

## Sección 1: Nodos básicos

- [x] Ejercicio 1.1: Crear un nodo simple
    Escribe un nodo en Python (rclpy) y otro en C++ (rclcpp) que simplemente imprima "¡Hola desde mi nodo!" cada segundo.
    Usa Timer para programar el mensaje repetitivo.

- [x] Ejercicio 1.2: Nodo con argumentos de entrada
    Modifica el nodo anterior para aceptar un argumento al iniciarse (por ejemplo, el mensaje a imprimir).
    Ejecuta el nodo con diferentes argumentos desde la terminal.

## Sección 2: Publicadores y suscriptores

- [x] Ejercicio 2.1: Crear un publicador
    Crea un nodo que publique un entero aleatorio entre 1 y 100 en un tópico llamado /random_number a un ritmo de 1 Hz.

- [x] Ejercicio 2.2: Crear un suscriptor
    Crea un nodo que escuche el tópico /random_number y muestre en la consola si el número recibido es par o impar.

- [x] Ejercicio 2.3: Publicador y suscriptor combinados
    *Modifica* el suscriptor para que publique un mensaje en un nuevo tópico /processed_number, indicando si el número es par o impar.

## Sección 3: Servicios

- [x] Ejercicio 3.1: Crear un servicio básico
    Crea un servicio que tome un número entero como entrada y devuelva su cuadrado como resultado.
    Prueba el servicio utilizando ros2 service call.

- [x] Ejercicio 3.2: Cliente y servicio
    Crea un cliente que llame al servicio del ejercicio anterior con números generados aleatoriamente.

- [x] Ejercicio 3.3: Servicio y cliente en diferentes dispositivos
    Configura el servicio para que se ejecute en la Raspberry Pi y el cliente en tu computadora. Configura la red de ROS2 para permitir la comunicación entre los dispositivos.

## Sección 4: Mensajes personalizados

- [x] Ejercicio 4.1: Crear un mensaje personalizado
    Define un mensaje que contenga:
        Un entero (int32).
        Un texto (string).
        Un arreglo de enteros (int32[]).
    Usa este mensaje en un publicador y un suscriptor.

- [x] Ejercicio 4.2: Mensaje personalizado con lógica
    Modifica el suscriptor del ejercicio anterior para calcular y publicar el promedio de los valores en el arreglo del mensaje.

## Sección 5: Networking

- [ ] Ejercicio 5.1: Configurar un publicador y suscriptor en diferentes dispositivos
    Configura un publicador en la ESP32 utilizando micro-ROS para transmitir un valor booleano en el tópico /status.
    Configura un suscriptor en la Raspberry Pi para recibir y mostrar el mensaje.

- [ ] Ejercicio 5.2: Servicio entre dispositivos
    Configura un servicio en la Raspberry Pi y un cliente en la ESP32 que solicite un cálculo básico (por ejemplo, suma de dos números).

## Sección 6: Acciones, RViz y Gazebo

- [ ] Ejercicio 6.1: Crear una acción
    Crea una acción que tome como entrada un número entero y emita una serie de números del 1 al valor ingresado, publicando el progreso como porcentaje.

- [ ] Ejercicio 6.2: Visualización en RViz
    Usa RViz para visualizar un LaserScan simulado con un publicador que genere datos aleatorios.

- [ ] Ejercicio 6.3: Simulación en Gazebo
    Carga un robot básico en Gazebo y escribe un nodo para moverlo en una trayectoria circular mediante comandos de velocidad (cmd_vel).

# Serie de ejercicios "avanzados"

Aquí tienes una versión más creativa de la serie de ejercicios, con ejemplos que plantean escenarios reales y fomentan la imaginación mientras practicas:


## Sección 1: Nodos avanzados

- [ ] Ejercicio 1.1: Nodo contador con reinicio
    Crea un nodo que cuente de 0 a 100 en incrementos de 1 por segundo, pero reinicie el conteo si recibe un mensaje en un tópico /reset_counter.

- [ ] Ejercicio 1.2: Nodo reloj mundial
    Crea un nodo que, cada segundo, publique la hora actual en formato UTC y permita cambiar la zona horaria mediante un servicio.

## Sección 2: Publicadores y suscriptores

- [ ] Ejercicio 2.1: Publicador de clima
    Crea un nodo que publique datos de temperatura, humedad y presión simulados en un tópico /weather_data.
    Los valores deben variar de forma pseudoaleatoria dentro de un rango razonable.

- [ ] Ejercicio 2.2: Suscriptor con alerta
    Crea un nodo que reciba los datos de /weather_data y publique una alerta en un nuevo tópico /weather_alert si la temperatura supera los 40 °C o la humedad cae por debajo del 10 %.

- [ ] Ejercicio 2.3: Publicador "piñata"
    Publica mensajes con texto en /pinata. Cuando el texto sea "golpe", incrementa un contador. Cuando llegue a 10, publica "¡Rompiste la piñata!".

## Sección 3: Servicios

- [ ] Ejercicio 3.1: Generador de mapas
    Crea un servicio que genere un "mapa" cuadrado en 2D de 10x10 con valores aleatorios entre 0 y 1. Devuelve este mapa al cliente, que lo imprimirá en un formato legible como matriz.

- [ ] Ejercicio 3.2: Rescatista virtual
    Diseña un servicio que reciba coordenadas en un mapa 2D y devuelva las instrucciones para llegar desde un punto inicial fijo hasta esas coordenadas usando movimientos básicos (arriba, abajo, izquierda, derecha).

## Sección 4: Mensajes personalizados

- [ ] Ejercicio 4.1: Informe meteorológico
    Define un mensaje que contenga:
        string: la ciudad.
        float64: temperatura.
        float64: velocidad del viento.
        string: una recomendación (por ejemplo, "Lleva paraguas").
    Usa este mensaje en un publicador y un suscriptor.

- [ ] Ejercicio 4.2: Sistema de inventario
    Crea un mensaje personalizado para manejar un inventario básico con:
        string: nombre del objeto.
        int32: cantidad disponible.
        float64: precio unitario.
    Crea un nodo que publique cambios en el inventario y otro que calcule el valor total de los objetos.

## Sección 5: Networking

- [ ] Ejercicio 5.1: Monitor de salud
    Configura una ESP32 con micro-ROS para publicar datos simulados de salud (frecuencia cardíaca y oxígeno en sangre) en un tópico /health_monitor.
    Recibe los datos en la Raspberry Pi y muestra alertas si los valores salen de los rangos normales.

- [ ] Ejercicio 5.2: Botón de emergencia
    Configura un botón en la ESP32 que publique un mensaje booleano en un tópico /emergency. El nodo en la Raspberry Pi debe suscribirse y ejecutar un comando predefinido al recibir el mensaje (como enviar un email o guardar un log).

## Sección 6: Acciones, RViz y Gazebo

- [ ] Ejercicio 6.1: Robot recolector
    Crea una acción para un robot simulado que recolecte "objetos" en un mapa 2D. La acción debe recibir las coordenadas de un objeto y publicar el progreso mientras el robot se mueve hacia ellas.

- [ ] Ejercicio 6.2: Animación en RViz
    Diseña un nodo que publique un marcador en RViz que cambie de color y posición cada segundo, simulando una animación de luces.

- [ ] Ejercicio 6.3: Explorador de laberinto en Gazebo
    Carga un laberinto en Gazebo y diseña un nodo que controle un robot móvil para recorrerlo, utilizando sensores para evitar paredes.