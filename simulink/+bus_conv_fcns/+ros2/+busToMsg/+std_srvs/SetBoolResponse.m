function rosmsgOut = SetBoolResponse(slBusIn, rosmsgOut)
%#codegen
%   Copyright 2021 The MathWorks, Inc.
    rosmsgOut.success = logical(slBusIn.success);
    rosmsgOut.message = char(slBusIn.message);
    if slBusIn.message_SL_Info.CurrentLength < numel(slBusIn.message)
    rosmsgOut.message(slBusIn.message_SL_Info.CurrentLength+1:numel(slBusIn.message)) = [];
    end
end
