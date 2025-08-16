;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::MotorControlModes)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'MotorControlModes (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::MOTORCONTROLMODES")
  (make-package "ROBOTICA_MSGS::MOTORCONTROLMODES"))

(in-package "ROS")
;;//! \htmlinclude MotorControlModes.msg.html


(intern "*RPM_MODE*" (find-package "ROBOTICA_MSGS::MOTORCONTROLMODES"))
(shadow '*RPM_MODE* (find-package "ROBOTICA_MSGS::MOTORCONTROLMODES"))
(defconstant robotica_msgs::MotorControlModes::*RPM_MODE* 0)
(intern "*DUTY_CYCLE_MODE*" (find-package "ROBOTICA_MSGS::MOTORCONTROLMODES"))
(shadow '*DUTY_CYCLE_MODE* (find-package "ROBOTICA_MSGS::MOTORCONTROLMODES"))
(defconstant robotica_msgs::MotorControlModes::*DUTY_CYCLE_MODE* 1)

(defun robotica_msgs::MotorControlModes-to-symbol (const)
  (cond
        ((= const 0) 'robotica_msgs::MotorControlModes::*RPM_MODE*)
        ((= const 1) 'robotica_msgs::MotorControlModes::*DUTY_CYCLE_MODE*)
        (t nil)))

(defclass robotica_msgs::MotorControlModes
  :super ros::object
  :slots (_motor_control_modes _stamp ))

(defmethod robotica_msgs::MotorControlModes
  (:init
   (&key
    ((:motor_control_modes __motor_control_modes) (make-array 0 :initial-element 0 :element-type :char))
    ((:stamp __stamp) (instance ros::time :init))
    )
   (send-super :init)
   (setq _motor_control_modes __motor_control_modes)
   (setq _stamp __stamp)
   self)
  (:motor_control_modes
   (&optional __motor_control_modes)
   (if __motor_control_modes (setq _motor_control_modes __motor_control_modes)) _motor_control_modes)
  (:stamp
   (&optional __stamp)
   (if __stamp (setq _stamp __stamp)) _stamp)
  (:serialization-length
   ()
   (+
    ;; uint8[] _motor_control_modes
    (* 1    (length _motor_control_modes)) 4
    ;; time _stamp
    8
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; uint8[] _motor_control_modes
     (write-long (length _motor_control_modes) s)
     (princ _motor_control_modes s)
     ;; time _stamp
       (write-long (send _stamp :sec) s) (write-long (send _stamp :nsec) s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; uint8[] _motor_control_modes
   (let ((n (sys::peek buf ptr- :integer))) (incf ptr- 4)
     (setq _motor_control_modes (make-array n :element-type :char))
     (replace _motor_control_modes buf :start2 ptr-) (incf ptr- n))
   ;; time _stamp
     (send _stamp :sec (sys::peek buf ptr- :integer)) (incf ptr- 4)  (send _stamp :nsec (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;;
   self)
  )

(setf (get robotica_msgs::MotorControlModes :md5sum-) "ac0db9b2e791457b4d2e05d0ab20b89c")
(setf (get robotica_msgs::MotorControlModes :datatype-) "robotica_msgs/MotorControlModes")
(setf (get robotica_msgs::MotorControlModes :definition-)
      "# Motor Control Modes Message
# Contains the control mode (RPM or duty cycle) for each motor

# Control mode constants
uint8 RPM_MODE = 0
uint8 DUTY_CYCLE_MODE = 1

# Array of control modes for each motor (0 = RPM, 1 = duty cycle)
uint8[] motor_control_modes

# Timestamp
time stamp

")



(provide :robotica_msgs/MotorControlModes "ac0db9b2e791457b4d2e05d0ab20b89c")


