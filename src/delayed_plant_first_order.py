from first_order_plant import First_Order_Plant
from collections import deque

class Delayed_FirstOrderPlant(First_Order_Plant):
    def __init__(self, tau, K, theta,y0=0):
        super().__init__(tau,K,y0)
        self.theta=theta
        self.u_queue=None
    def step(self,u,dt):
        if self.u_queue is None:
            total_steps=int(round((self.theta/dt)))
            self.u_queue=deque([0]*total_steps)
        self.u_queue.append(u)
        u_popped=self.u_queue.popleft()
        return super().step(u_popped,dt)

if __name__=="__main__":
    delayedplant=Delayed_FirstOrderPlant(5,2,1)
    for i in range(300):
        
         reponse=delayedplant.step(1,0.01)
         if i in [0, 50, 99, 100, 101, 200, 299]:
             print(reponse)
        
        
        

        



