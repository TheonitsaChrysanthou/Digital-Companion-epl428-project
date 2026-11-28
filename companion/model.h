#ifndef MODEL_H
#define MODEL_H

struct Model {
    int p = 0, q = 0;
    double phi[3] = {0}, theta[3] = {0};
    double sigma2 = 0, aic = 1e18;
};

#endif
