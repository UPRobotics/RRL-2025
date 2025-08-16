#!/usr/bin/env python3
import rospy
import time
from robotica_msgs.msg import ControlState
import pygame

def main():
    # Inicializar pygame
    pygame.init()
    pygame.joystick.init()

    # Verificar si hay controladores conectados
    if pygame.joystick.get_count() == 0:
        rospy.logerr("No se encontró ningún controlador.")
        return

    # Obtener el primer controlador
    joystick = pygame.joystick.Joystick(0)
    joystick.init()

    rospy.loginfo(f"Controlador conectado: {joystick.get_name()}")

    # Inicializar el nodo ROS
    rospy.init_node('control', anonymous=True)
    pub = rospy.Publisher('control_state', ControlState, queue_size=10)
    rate = rospy.Rate(10)  # 30 Hz

    # Variables para anti-debounce de botones
    button_last_press_time = {}
    debounce_delay = 0.2  # 200ms de retardo anti-debounce
    
    # Variables para control de frecuencia de mensajes no significantes
    non_significant_counter = 0
    non_significant_frequency = 3  # Enviar cada 3 ciclos (1/3 de frecuencia)

    try:
        while not rospy.is_shutdown():
            # Crear un mensaje ROS
            msg = ControlState()

            # Leer los ejes con dead zone y escala a 12,000 RPM
            dead_zone = 0.1
            msg.axes = []
            for i in range(joystick.get_numaxes()):
                val = joystick.get_axis(i)
                if abs(val) < dead_zone:
                    rpm = 0
                else:
                    rpm = round(val  , 3)
                msg.axes.append(rpm)

            # Leer los botones con anti-debounce
            current_time = time.time()
            raw_buttons = [joystick.get_button(i) for i in range(joystick.get_numbuttons())]
            msg.buttons = []
            
            for i, button_pressed in enumerate(raw_buttons):
                if button_pressed:
                    # Botones 4 y 5 (gripper): sin anti-debounce, envían True mientras estén presionados
                    if i == 4 or i == 5:
                        msg.buttons.append(True)
                    else:
                        # Otros botones: usar anti-debounce normal
                        if i not in button_last_press_time or (current_time - button_last_press_time[i]) > debounce_delay:
                            msg.buttons.append(True)
                            button_last_press_time[i] = current_time
                        else:
                            msg.buttons.append(False)  # Ignorar por debounce
                else:
                    msg.buttons.append(False)

            # Leer el D-Pad (sombrero)
            if joystick.get_numhats() > 0:
                msg.hat = list(joystick.get_hat(0))
            else:
                msg.hat = [0, 0]

            # Verificar si hay valores significativos (diferentes de 0)
            has_significant_values = (
                any(axis != 0 for axis in msg.axes) or  # Algún eje tiene valor
                any(button for button in msg.buttons) or  # Algún botón está presionado
                any(hat_val != 0 for hat_val in msg.hat)  # D-Pad tiene movimiento
            )
            
            # Publicar mensajes según su significancia
            if has_significant_values:
                # Mensaje significante: publicar inmediatamente
                pub.publish(msg)
                rospy.loginfo(f"Publicado (significante): {msg}")
            else:
                # Mensaje no significante: publicar cada 3 ciclos (1/3 de frecuencia)
                non_significant_counter += 1
                if non_significant_counter >= non_significant_frequency:
                    pub.publish(msg)
                    rospy.loginfo(f"Publicado (no significante): {msg}")
                    non_significant_counter = 0  # Reiniciar contador

            # Procesar eventos de pygame
            pygame.event.pump()
            rate.sleep()

    except rospy.ROSInterruptException:
        rospy.loginfo("Programa terminado.")
    finally:
        # Cerrar pygame
        pygame.quit()

if __name__ == "__main__":
    main()
