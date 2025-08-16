;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::MotorConnectionStatus)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'MotorConnectionStatus (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::MOTORCONNECTIONSTATUS")
  (make-package "ROBOTICA_MSGS::MOTORCONNECTIONSTATUS"))

(in-package "ROS")
;;//! \htmlinclude MotorConnectionStatus.msg.html


(defclass robotica_msgs::MotorConnectionStatus
  :super ros::object
  :slots (_motor_names _connection_status _last_seen _stamp ))

(defmethod robotica_msgs::MotorConnectionStatus
  (:init
   (&key
    ((:motor_names __motor_names) (let (r) (dotimes (i 0) (push "" r)) r))
    ((:connection_status __connection_status) (let (r) (dotimes (i 0) (push nil r)) r))
    ((:last_seen __last_seen) (let (r) (dotimes (i 0) (push "" r)) r))
    ((:stamp __stamp) (instance ros::time :init))
    )
   (send-super :init)
   (setq _motor_names __motor_names)
   (setq _connection_status __connection_status)
   (setq _last_seen __last_seen)
   (setq _stamp __stamp)
   self)
  (:motor_names
   (&optional __motor_names)
   (if __motor_names (setq _motor_names __motor_names)) _motor_names)
  (:connection_status
   (&optional __connection_status)
   (if __connection_status (setq _connection_status __connection_status)) _connection_status)
  (:last_seen
   (&optional __last_seen)
   (if __last_seen (setq _last_seen __last_seen)) _last_seen)
  (:stamp
   (&optional __stamp)
   (if __stamp (setq _stamp __stamp)) _stamp)
  (:serialization-length
   ()
   (+
    ;; string[] _motor_names
    (apply #'+ (mapcar #'(lambda (x) (+ 4 (length x))) _motor_names)) 4
    ;; bool[] _connection_status
    (* 1    (length _connection_status)) 4
    ;; string[] _last_seen
    (apply #'+ (mapcar #'(lambda (x) (+ 4 (length x))) _last_seen)) 4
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
     ;; bool[] _connection_status
     (write-long (length _connection_status) s)
     (dotimes (i (length _connection_status))
       (if (elt _connection_status i) (write-byte -1 s) (write-byte 0 s))
       )
     ;; string[] _last_seen
     (write-long (length _last_seen) s)
     (dolist (elem _last_seen)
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
   ;; bool[] _connection_status
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _connection_status (make-list n))
     (dotimes (i n)
     (setf (elt _connection_status i) (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
     ))
   ;; string[] _last_seen
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _last_seen (make-list n))
     (dotimes (i n)
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setf (elt _last_seen i) (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
     ))
   ;; time _stamp
     (send _stamp :sec (sys::peek buf ptr- :integer)) (incf ptr- 4)  (send _stamp :nsec (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;;
   self)
  )

(setf (get robotica_msgs::MotorConnectionStatus :md5sum-) "74e668a1b6b8fe5fb345fb4b54315e6f")
(setf (get robotica_msgs::MotorConnectionStatus :datatype-) "robotica_msgs/MotorConnectionStatus")
(setf (get robotica_msgs::MotorConnectionStatus :definition-)
      "# Motor Connection Status Message
# Contains the connection status for each motor

string[] motor_names           # Names of the motors
bool[] connection_status       # True if connected, False if disconnected
string[] last_seen            # Timestamp of last successful communication
time stamp                    # Message timestamp

")



(provide :robotica_msgs/MotorConnectionStatus "74e668a1b6b8fe5fb345fb4b54315e6f")


