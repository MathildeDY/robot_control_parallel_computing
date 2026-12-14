using Optim
using LinearAlgebra
using JuMP
using Ipopt
using Statistics
using SharedArrays

 #connexion avec VREP
PATHCSIM="P:\\MEA5\\Modelisation_CA\\TP2_cmd_parallele";
@everywhere include("P:\\MEA5\\Modelisation_CA\\TP2_cmd_parallele\\lib-robotique.jl")
include("P:\\MEA5\\Modelisation_CA\\TP2_cmd_parallele\\Lib-CSim.jl")

global clientID=startsimulation(simx_opmode_oneshot) # On lance une instance de connexion avec VREP

if clientID==0 println("Connexion établie")
    else println("Erreur de connexion")
end

function init_pos()
    qinit=[0.0,0.0,0.0,0.0,0.0,0.0,0.0]
    setjointposition(clientID,qinit,7,0,objectname_kuka)
    sleep(1)
    θ0=[0.3029154865368176, -0.17458272378848924, -0.15937731710095704, -1.3445489843065805, -0.02554540781307999, 0.3003238577461068, 0.0]
    setjointposition(clientID,θ0,7,0,objectname_kuka)
    sleep(1)
end

T7=zeros(4,4);
init_pos()

global rob=CreateRobotKukaLwr();

theta0=[ 0.3029154865368176, -0.17458272378848924, -0.15937731710095704, -1.3445489843065805, -0.02554540781307999, 0.3003238577461068, 0.0];
global Pos_init=[-0.3668,-0.0379,0.8634];
global Pref=[0.15,-0.0379,0.5];
thetamin=[-1.2, -1.2, -1.2, -1.2, -1.2, -1.2, -1.2];
thetamax=[1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0];

# Déterminer theta0 (formule dans l'énoncé)
function f(x)
    T = MGD(x, rob)
    pos = T[1:3, 4] # Extraction de la position
    return norm(Pref - pos)^2
end

## Partie 1 MGI

# Clipper theta0 strictement à l'intérieur des bornes
epsilon = 0.01  # marge par rapport aux bornes
theta0_clipped = clamp.(theta0, thetamin .+ epsilon, thetamax .- epsilon)

#@time results = optimize(f, theta0, LBFGS())
@time results=optimize(f,thetamin, thetamax, theta0_clipped, IPNewton() )

global theta=Optim.minimizer(results)