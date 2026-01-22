#const maxT=15.

% =============================
% Input Parsing & Transformation
% =============================

% --- Count entities ---
columns(C)  :- C = #count{X : init(object(node,_), value(at, pair(X,_)))}.
rows(R)     :- R = #count{Y : init(object(node,_), value(at, pair(_,Y)))}.
nodes(N)    :- N = #count{I : init(object(node,I), value(at, pair(_, _)))}.
shelves(S)  :- S = #count{I : init(object(shelf,I), value(at, pair(_, _)))}.
products(P) :- P = #count{I : init(object(product,I), value(on, pair(_, _)))}.
stations(S) :- S = #count{I : init(object(pickingStation,I), value(at, pair(_, _)))}.
orders(O)   :- O = #count{I : init(object(order,I), value(pickingStation,_))}.
robots(R)   :- R = #count{I : init(object(robot,I), value(at, pair(_, _)))}.

% --- Node definitions ---
node(Node)               :- init(object(node,Node), value(at, pair(X,Y))).
nodeLocated(Node, pair(X,Y)) :- init(object(node,Node), value(at, pair(X,Y))).
pair(X,Y)                :- init(object(node,_), value(at, pair(X,Y))).

% --- Highway location ---
highwayPath(Node)        :- init(object(highway,Node), value(at, pair(X,Y))).

% --- Station definitions ---
station(Station)               :- init(object(pickingStation,Station), value(at, pair(X,Y))).
stationLocated(Station, Node) :- init(object(pickingStation,Station), value(at, pair(X,Y))),
                                 init(object(node,Node), value(at, pair(X,Y))).

% --- Robot definitions ---
robot(Robot)                    :- init(object(robot,Robot), value(at, pair(X,Y))).
robotPosition(Robot, object(node,Node), 0) :-
    init(object(robot,Robot), value(at, pair(X,Y))),
    nodeLocated(Node, pair(X,Y)).

% --- Shelf definitions ---
shelf(Shelf)                    :- init(object(shelf,Shelf), value(at, pair(X,Y))).
shelfPosition(Shelf, object(node,Node), 0) :-
    init(object(shelf,Shelf), value(at, pair(X,Y))),
    nodeLocated(Node, pair(X,Y)).

% --- Product definitions ---
product(Product) :- init(object(product,Product), value(on, pair(_, _))).
productPlaced(Product, object(shelf,Shelf), with(quantity,Qty), 0) :-
    init(object(product,Product), value(on, pair(Shelf,Qty))).

% --- Order definitions ---
order(Order) :- init(object(order,Order), value(pickingStation,_)).

orderDetails(Order, object(node,Node), contains(Product,Qty), 0) :-
    init(object(order,Order), value(pickingStation,Station)),
    stationLocated(Station, Node),
    init(object(order,Order), value(line, pair(Product,Qty))).

% Defining the actions
step(0,1;0,-1;-1,0;1,0).

{robotStep(R,step(DX,DY),T):step(DX,DY)}1:- R=1..NR, robots(NR), T=0..TN,TN=maxT-1.
{liftShelf(R,S,T):shelf(S)}1:- R=1..NR, robots(NR), T=0..TN,TN=maxT-1.
{dropShelf(R,S,T):shelf(S)}1:- R=1..NR, robots(NR), T=0..TN,TN=maxT-1.
{completeOrder(R,O,with(S,P,D),T):orderDetails(O,object(node,ND),contains(P,OQ),T), productPlaced(P,object(shelf,S),with(quantity,PQ),T), D=1..PQ}1:- R=1..NR, robots(NR), T=0..TN,TN=maxT-1.

activity(object(robot,R),step(DX,DY),T):-robotStep(R,step(DX,DY),T).
activity(object(robot,R),pickup,T):-liftShelf(R,_,T).
activity(object(robot,R),putdown,T):-dropShelf(R,_,T).
activity(object(robot,R),deliver(O,P,D),T):-completeOrder(R,O,with(S,P,D),T).

% Applying action constraints 

:- activity(object(robot,R),A1,T), activity(object(robot,R),A2,T), A1!=A2.

:- robotPosition(R,object(node,ND),T), robotStep(_,step(DX,DY),T), nodeLocated(ND,pair(X,Y)), X+DX<1.
:- robotPosition(R,object(node,ND),T), robotStep(_,step(DX,DY),T), nodeLocated(ND,pair(X,Y)), Y+DY<1.
:- robotPosition(R,object(node,ND),T), robotStep(_,step(DX,DY),T), nodeLocated(ND,pair(X,Y)), X+DX>NC, columns(NC).
:- robotPosition(R,object(node,ND),T), robotStep(_,step(DX,DY),T), nodeLocated(ND,pair(X,Y)), Y+DY>NR, rows(NR).

:- 2{liftShelf(R,S,T): robot(R)}, shelf(S).
:- liftShelf(R,S1,T), shelfPosition(S2,object(robot,R),T).
:- liftShelf(R,S,T), shelfPosition(S,object(robot,R2),T).
:- liftShelf(R,S,T), shelfPosition(S,object(node,ND),T), not robotPosition(R,object(node,ND),T).

:- 2{dropShelf(R,S,T): robot(R)}, shelf(S).
:- dropShelf(R,S,T), not shelfPosition(S,object(robot,R),T).
:- dropShelf(R,S,T), robotPosition(R,object(node,ND),T), highwayPath(ND).

:- completeOrder(R,O,with(_,P,_),T), orderDetails(O,object(node,ND),contains(P,_),T), not robotPosition(R,object(node,ND),T).
:- completeOrder(R,O,with(S,P,_),T), productPlaced(P,object(shelf,S),with(quantity,_),T), not shelfPosition(S,object(robot,R),T).
:- completeOrder(R,O,with(S,P,D),T), orderDetails(O,object(node,ND),contains(P,OQ),T), D>OQ.
:- completeOrder(R,O,with(S,P,D),T), productPlaced(P,object(shelf,S),with(quantity,PQ),T), D>PQ.

% Applying state constraints 

:- stationLocated(_,ND), highwayPath(ND).
:- shelfPosition(S,object(node,ND),_), highwayPath(ND).

:- 2{robotPosition(R,object(node,ND),T):node(ND)}, robot(R), T=0..maxT.
:- 2{robotPosition(R,object(node,ND),T):robot(R)}, node(ND), T=0..maxT.
:- robotPosition(R1,object(node,ND1),T), robotPosition(R1,object(node,ND2),T+1), robotPosition(R2,object(node,ND2),T), robotPosition(R2,object(node,ND1),T+1), R1!=R2.

:- 2{shelfPosition(S,object(robot,R),T): robot(R)}, shelf(S), T=0..maxT.
:- 2{shelfPosition(S,object(robot,R),T): shelf(S)}, robot(R), T=0..maxT.
:- 2{shelfPosition(S,object(node,ND),T): node(ND)}, shelf(S), T=0..maxT.
:- 2{shelfPosition(S,object(node,ND),T): shelf(S)}, node(ND), T=0..maxT.
:- shelfPosition(S,object(node,_),T), shelfPosition(S,object(robot,_),T).

% Effects of actions on the state

robotPosition(R,object(node,NewND),T+1):- robotPosition(R,object(node,ND),T), nodeLocated(ND,pair(X,Y)), nodeLocated(NewND, pair(X+DX,Y+DY)), robotStep(R,step(DX,DY),T).
shelfPosition(S,object(robot,R),T+1):- liftShelf(R,S,T), shelfPosition(S,object(node,ND),T), robotPosition(R,object(node,ND),T).
shelfPosition(S,object(node,ND),T+1):- dropShelf(R,S,T), shelfPosition(S,object(robot,R),T), robotPosition(R,object(node,ND),T).
orderDetails(O,object(node,ND),contains(P,OQ-DQ),T+1):- completeOrder(R,O,with(S,P,DQ),T), orderDetails(O,object(node,ND),contains(P,OQ),T).
productPlaced(P,object(shelf,S),with(quantity,PQ-DQ),T+1):- completeOrder(R,O,with(S,P,DQ),T), productPlaced(P,object(shelf,S),with(quantity,PQ),T).

% Maintaing the state during movement/stationary periods (inertia)

robotPosition(R,object(node,ND),T+1):- robotPosition(R,object(node,ND),T), not robotStep(R,step(_,_),T), T<maxT.
shelfPosition(S,object(node,ND),T+1):-shelfPosition(S,object(node,ND),T), not liftShelf(_,S,T), T<maxT.
shelfPosition(S,object(robot,R),T+1):-shelfPosition(S,object(robot,R),T), not dropShelf(R,S,T), T<maxT.
orderDetails(O,object(node,ND),contains(P,OQ),T+1):- orderDetails(O,object(node,ND),contains(P,OQ),T), productPlaced(P,object(shelf,S),with(quantity,PQ),T), not completeOrder(_,O,with(S,P,_),T), T<maxT.
productPlaced(P,object(shelf,S),with(quantity,PQ),T+1):- productPlaced(P,object(shelf,S),with(quantity,PQ),T), not completeOrder(_,_,with(S,P,_),T), T<maxT.

:- not orderDetails(O,object(node,_),contains(P,0),maxT), orderDetails(O,object(node,_),contains(P,_),0).

totalActions(N):-N=#sum{1,O,A,T:activity(O,A,T)}.
totalTime(N-1):-N=#count{T:activity(O,A,T)}.

#minimize{1,O,A,T:activity(O,A,T)}.
#minimize{T:activity(O,A,T)}.

#show activity/3.
#show totalActions/1.
#show totalTime/1.
