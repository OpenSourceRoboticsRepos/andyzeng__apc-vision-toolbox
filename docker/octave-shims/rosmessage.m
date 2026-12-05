function m = rosmessage(type)
% Octave shim: ROS messages are only used as containers in pose_estimation; return a struct.
m = struct('MessageType', type);
end
