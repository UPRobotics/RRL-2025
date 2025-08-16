;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::Data)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'Data (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::DATA")
  (make-package "ROBOTICA_MSGS::DATA"))

(in-package "ROS")
;;//! \htmlinclude Data.msg.html


(defclass robotica_msgs::Data
  :super ros::object
  :slots (_sensors ))

(defmethod robotica_msgs::Data
  (:init
   (&key
    ((:sensors __sensors) (make-array 0 :initial-element 0.0 :element-type :float))
    )
   (send-super :init)
   (setq _sensors __sensors)
   self)
  (:sensors
   (&optional __sensors)
   (if __sensors (setq _sensors __sensors)) _sensors)
  (:serialization-length
   ()
   (+
    ;; float32[] _sensors
    (* 4    (length _sensors)) 4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float32[] _sensors
     (write-long (length _sensors) s)
     (dotimes (i (length _sensors))
       (sys::poke (elt _sensors i) (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
       )
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float32[] _sensors
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _sensors (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _sensors i) (sys::peek buf ptr- :float)) (incf ptr- 4)
     ))
   ;;
   self)
  )

(setf (get robotica_msgs::Data :md5sum-) "30c5026486a7f98b28ab54df66c370a3")
(setf (get robotica_msgs::Data :datatype-) "robotica_msgs/Data")
(setf (get robotica_msgs::Data :definition-)
      "float32[] sensors

")



(provide :robotica_msgs/Data "30c5026486a7f98b28ab54df66c370a3")


