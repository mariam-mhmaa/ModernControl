function u = furuta_pwm(v,enable)
% Same nominal 15-count compensation and 8-bit quantization as supplied model.
if ~enable || ~isfinite(v), u=0; return; end
v=min(max(v,-12),12);
u=sign(v)*min(255,round(abs(v)*255/12+15))*12/255;
end
