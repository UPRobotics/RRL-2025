;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::MotorNames)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'MotorNames (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::MOTORNAMES")
  (make-package "ROBOTICA_MSGS::MOTORNAMES"))

(in-package "ROS")
;;//! \htmlinclude MotorNames.msg.html


(defclass robotica_msgs::MotorNames
  :super ros::object
  :slots (_motor_names _serial_ports _stamp ))

(defmethod robotica_msgs::MotorNames
  (:init
   (&key
    ((:motor_names __motor_names) (let (r) (dotimes (i 0) (push "" r)) r))
    ((:serial_ports __serial_ports) (let (r) (dotimes (i 0) (push "" r)) r))
    ((:stamp __stamp) (instance ros::time :init))
    )
   (send-super :init)
   (setq _motor_names __motor_names)
   (setq _serial_ports __serial_ports)
   (setq _stamp __stamp)
   self)
  (:motor_names
   (&optional __motor_names)
   (if __motor_names (setq _motor_names __motor_names)) _motor_names)
  (:serial_ports
   (&optional __serial_ports)
   (if __serial_ports (setq _serial_ports __serial_ports)) _serial_ports)
  (:stamp
   (&optional __stamp)
   (if __stamp (setq _stamp __stamp)) _stamp)
  (:serialization-length
   ()
   (+
    ;; string[] _motor_names
    (apply #'+ (mapcar #'(lambda (x) (+ 4 (length x))) _motor_names)) 4
    ;; string[] _serial_ports
    (apply #'+ (mapcar #'(lambda (x) (+ 4 (length x))) _serial_ports)) 4
    ;; time _stamp
    8
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; string[] _motor_names
     (write-long (length _motor_names) s)
     (dolist (elem _motor_names)
       (write-long (length elem) s) (princ elem s)
       )
     ;; string[] _serial_ports
     (write-long (length _serial_ports) s)
     (dolist (elem _serial_ports)
       (write-long (length elem) s) (princ elem s)
       )
     ;; time _stamp
       (write-long (send _stamp :sec) s) (write-long (send _stamp :nsec) s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; string[] _motor_names
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _motor_names (make-list n))
     (dotimes (i n)
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setf (elt _motor_names i) (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
     ))
   ;; string[] _serial_ports
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _serial_ports (make-list n))
     (dotimes (i n)
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setf (elt _serial_ports i) (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
     ))
   ;; time _stamp
     (send _stamp :sec (sys::peek buf ptr- :integer)) (incf ptr- 4)  (send _stamp :nsec (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;;
   self)
  )

(setf (get robotica_msgs::MotorNames :md5sum-) "4d2800ae35e1831ff78974745f5e168d")
(setf (get robotica_msgs::MotorNames :datatype-) "robotica_msgs/MotorNames")
(setf (get robotica_msgs::MotorNames :definition-)
      "# Motor Names Message
# Contains the names/descriptions of all motors in the robot system

# Array of motor names corresponding to Motor 1, Motor 2, etc.
string[] motor_names

# Array of serial ports corresponding to Motor 1, Motor 2, etc.
string[] serial_ports

# Timestamp
time stamp

")



(provide :robotica_msgs/MotorNames "4d2800ae35e1831ff78974745f5e168d")


