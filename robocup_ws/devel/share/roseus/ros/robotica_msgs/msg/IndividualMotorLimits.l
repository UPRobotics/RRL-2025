;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::IndividualMotorLimits)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'IndividualMotorLimits (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::INDIVIDUALMOTORLIMITS")
  (make-package "ROBOTICA_MSGS::INDIVIDUALMOTORLIMITS"))

(in-package "ROS")
;;//! \htmlinclude IndividualMotorLimits.msg.html


(defclass robotica_msgs::IndividualMotorLimits
  :super ros::object
  :slots (_rpm_limits _duty_cycle_limits _stamp ))

(defmethod robotica_msgs::IndividualMotorLimits
  (:init
   (&key
    ((:rpm_limits __rpm_limits) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:duty_cycle_limits __duty_cycle_limits) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:stamp __stamp) (instance ros::time :init))
    )
   (send-super :init)
   (setq _rpm_limits __rpm_limits)
   (setq _duty_cycle_limits __duty_cycle_limits)
   (setq _stamp __stamp)
   self)
  (:rpm_limits
   (&optional __rpm_limits)
   (if __rpm_limits (setq _rpm_limits __rpm_limits)) _rpm_limits)
  (:duty_cycle_limits
   (&optional __duty_cycle_limits)
   (if __duty_cycle_limits (setq _duty_cycle_limits __duty_cycle_limits)) _duty_cycle_limits)
  (:stamp
   (&optional __stamp)
   (if __stamp (setq _stamp __stamp)) _stamp)
  (:serialization-length
   ()
   (+
    ;; float32[] _rpm_limits
    (* 4    (length _rpm_limits)) 4
    ;; float32[] _duty_cycle_limits
    (* 4    (length _duty_cycle_limits)) 4
    ;; time _stamp
    8
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float32[] _rpm_limits
     (write-long (length _rpm_limits) s)
     (dotimes (i (length _rpm_limits))
       (sys::poke (elt _rpm_limits i) (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
       )
     ;; float32[] _duty_cycle_limits
     (write-long (length _duty_cycle_limits) s)
     (dotimes (i (length _duty_cycle_limits))
       (sys::poke (elt _duty_cycle_limits i) (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
       )
     ;; time _stamp
       (write-long (send _stamp :sec) s) (write-long (send _stamp :nsec) s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float32[] _rpm_limits
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _rpm_limits (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _rpm_limits i) (sys::peek buf ptr- :float)) (incf ptr- 4)
     ))
   ;; float32[] _duty_cycle_limits
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _duty_cycle_limits (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _duty_cycle_limits i) (sys::peek buf ptr- :float)) (incf ptr- 4)
     ))
   ;; time _stamp
     (send _stamp :sec (sys::peek buf ptr- :integer)) (incf ptr- 4)  (send _stamp :nsec (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;;
   self)
  )

(setf (get robotica_msgs::IndividualMotorLimits :md5sum-) "eaddebd6422045dc62a164d3ac544b4e")
(setf (get robotica_msgs::IndividualMotorLimits :datatype-) "robotica_msgs/IndividualMotorLimits")
(setf (get robotica_msgs::IndividualMotorLimits :definition-)
      "# Individual Motor Limits Message
# Contains RPM and duty cycle limits for each motor individually

# Arrays of limits for each motor (indexed by motor number - 1)
# For example, index 0 = Motor 1, index 1 = Motor 2, etc.

# RPM limits for each motor
float32[] rpm_limits

# Duty cycle limits for each motor (range 0.0 to 1.0)
float32[] duty_cycle_limits

# Timestamp
time stamp

")



(provide :robotica_msgs/IndividualMotorLimits "eaddebd6422045dc62a164d3ac544b4e")


