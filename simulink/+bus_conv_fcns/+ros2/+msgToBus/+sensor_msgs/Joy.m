function slBusOut = Joy(msgIn, slBusOut, varargin)
%#codegen
%   Copyright 2021-2022 The MathWorks, Inc.
    currentlength = length(slBusOut.header);
    for iter=1:currentlength
        slBusOut.header(iter) = bus_conv_fcns.ros2.msgToBus.std_msgs.Header(msgIn.header(iter),slBusOut(1).header(iter),varargin{:});
    end
    slBusOut.header = bus_conv_fcns.ros2.msgToBus.std_msgs.Header(msgIn.header,slBusOut(1).header,varargin{:});
    maxlength = length(slBusOut.axes);
    recvdlength = length(msgIn.axes);
    currentlength = min(maxlength, recvdlength);
    if (max(recvdlength) > maxlength) && ...
            isequal(varargin{1}{1},ros.slros.internal.bus.VarLenArrayTruncationAction.EmitWarning)
        diag = MSLDiagnostic([], ...
                             message('ros:slros:busconvert:TruncatedArray', ...
                                     'axes', msgIn.MessageType, maxlength, max(recvdlength), maxlength, varargin{2}));
        reportAsWarning(diag);
    end
    slBusOut.axes_SL_Info.ReceivedLength = uint32(recvdlength);
    slBusOut.axes_SL_Info.CurrentLength = uint32(currentlength);
    slBusOut.axes = single(msgIn.axes(1:slBusOut.axes_SL_Info.CurrentLength));
    if recvdlength < maxlength
    slBusOut.axes(recvdlength+1:maxlength) = 0;
    end
    maxlength = length(slBusOut.buttons);
    recvdlength = length(msgIn.buttons);
    currentlength = min(maxlength, recvdlength);
    if (max(recvdlength) > maxlength) && ...
            isequal(varargin{1}{1},ros.slros.internal.bus.VarLenArrayTruncationAction.EmitWarning)
        diag = MSLDiagnostic([], ...
                             message('ros:slros:busconvert:TruncatedArray', ...
                                     'buttons', msgIn.MessageType, maxlength, max(recvdlength), maxlength, varargin{2}));
        reportAsWarning(diag);
    end
    slBusOut.buttons_SL_Info.ReceivedLength = uint32(recvdlength);
    slBusOut.buttons_SL_Info.CurrentLength = uint32(currentlength);
    slBusOut.buttons = int32(msgIn.buttons(1:slBusOut.buttons_SL_Info.CurrentLength));
    if recvdlength < maxlength
    slBusOut.buttons(recvdlength+1:maxlength) = 0;
    end
end
