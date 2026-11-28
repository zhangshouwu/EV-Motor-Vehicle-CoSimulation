function [u,znext]=v4_current_controller_R2(ir,x,z,vdc,psiF)
% Same baseline PI gains and voltage limiter; flux feedforward follows plant flux.
er=ir-x(1:2); ff=[-4*x(3)*.00038*x(2);4*x(3)*(.00014*x(1)+psiF)]; raw=[.00014;.00038]*1200.*er+z+ff;
u=raw*min(1,max(0,.95*vdc/sqrt(3))/max(norm(raw),eps)); znext=z+1e-4*(9.6*er+1000*(u-raw));
end
