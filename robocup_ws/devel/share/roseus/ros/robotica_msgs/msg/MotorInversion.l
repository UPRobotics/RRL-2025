;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::MotorInversion)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'MotorInversion (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::MOTORINVERSION")
  (make-package "ROBOTICA_MSGS::MOTORINVERSION"))

(in-package "ROS")
;;//! \htmlinclude MotorInversion.msg.html


(defclass robotica_msgs::MotorInversion
  :super ros::object
  :slots (_motor_inversions ))

(defmethod robotica_msgs::MotorInversion
  (:init
   (&key
    ((:motor_inversions __motor_inversions) (let (r) (dotimes (i 0) (push nil r)) r))
    )
   (send-super :init)
   (setq _motor_inversions __motor_inversions)
   self)
  (:motor_inversions
   (&optional __motor_inversions)
   (if __motor_inversions (setq _motor_inversions __motor_inversions)) _motor_inversions)
  (:serialization-length
   ()
   (+
    ;; bool[] _motor_inversions
    (* 1    (length _motor_inversions)) 4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; bool[] _motor_inversions
     (write-long (length _motor_inversions) s)
     (dotimes (i (length _motor_inversions))
       (if (elt _motor_inversions i) (write-byte -1 s) (write-byte 0 s))
       )
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; bool[] _motor_inversions
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _motor_inversions (make-list n))
     (dotimes (i n)
     (setf (elt _motor_inversions i) (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
     ))
   ;;
   self)
  )

(setf (get robotica_msgs::MotorInversion :md5sum-) "b80d5eddf3a4209d8cfe941a01977c06")
(setf (get robotica_msgs::MotorInversion :datatype-) "robotica_msgs/MotorInversion")
(setf (get robotica_msgs::MotorInversion :definition-)
      "# Motor Inversion Settings Message
# Array of boolean values indicating whether each motor should be inverted
# The array index corresponds to the motor index in the telemetry data
# True = inverted, False = normal direction

bool[] motor_inversions

")



(provide :robotica_msgs/MotorInversion "b80d5eddf3a4209d8cfe941a01977c06")


