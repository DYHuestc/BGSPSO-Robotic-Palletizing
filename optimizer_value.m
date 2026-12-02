function y=optimizer_value(obj,x)
y=obj(x);
assert(isnumeric(y)&&isscalar(y)&&isreal(y)&&isfinite(y),'Objective must return a finite real scalar.');
end
