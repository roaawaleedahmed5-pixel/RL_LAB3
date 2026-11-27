function collided = checkCollision(x,y,theta,h,w,L,D)

% Robot corners before rotation
p = [h -h -h h; w w -w -w]/2;

% Rotation matrix
R = [cos(theta) -sin(theta);
     sin(theta)  cos(theta)];

% Rotate and translate robot corners
p = R*p + [x;y];

cx = p(1,:);
cy = p(2,:);

% Bottom shelves
collided = any(inpolygon([-L;L],[D;D],cx,cy));

collided = collided || ...
    any((cy < D) & (abs(cx) > L));

% Top shelf
collided = collided || ...
    any(inpolygon([-L;L],3*[D;D],cx,cy));

collided = collided || ...
    any((cy > 3*D) & (abs(cx) < L));

end