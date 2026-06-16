//
// Created by 17506 on 2026/3/16.
//
void mat_mul(int r,int c,int k,
             float A[r][k],
             float B[k][c],
             float C[r][c])
{
    for(int i=0;i<r;i++)
        for(int j=0;j<c;j++)
        {
            C[i][j]=0;

            for(int n=0;n<k;n++)
                C[i][j]+=A[i][n]*B[n][j];
        }
}

void mat_transpose(int r,int c,
                   float A[r][c],
                   float AT[c][r])
{
    for(int i=0;i<r;i++)
        for(int j=0;j<c;j++)
            AT[j][i]=A[i][j];
}

void mat_add(int r,int c,
             float A[r][c],
             float B[r][c],
             float C[r][c])
{
    for(int i=0;i<r;i++)
        for(int j=0;j<c;j++)
            C[i][j]=A[i][j]+B[i][j];
}

void mat_inv3(float A[3][3], float Ainv[3][3])
{
    float det =
        A[0][0]*(A[1][1]*A[2][2]-A[1][2]*A[2][1]) -
        A[0][1]*(A[1][0]*A[2][2]-A[1][2]*A[2][0]) +
        A[0][2]*(A[1][0]*A[2][1]-A[1][1]*A[2][0]);

    float invdet = 1.0f/det;

    Ainv[0][0]=(A[1][1]*A[2][2]-A[1][2]*A[2][1])*invdet;
    Ainv[0][1]=(A[0][2]*A[2][1]-A[0][1]*A[2][2])*invdet;
    Ainv[0][2]=(A[0][1]*A[1][2]-A[0][2]*A[1][1])*invdet;

    Ainv[1][0]=(A[1][2]*A[2][0]-A[1][0]*A[2][2])*invdet;
    Ainv[1][1]=(A[0][0]*A[2][2]-A[0][2]*A[2][0])*invdet;
    Ainv[1][2]=(A[0][2]*A[1][0]-A[0][0]*A[1][2])*invdet;

    Ainv[2][0]=(A[1][0]*A[2][1]-A[1][1]*A[2][0])*invdet;
    Ainv[2][1]=(A[0][1]*A[2][0]-A[0][0]*A[2][1])*invdet;
    Ainv[2][2]=(A[0][0]*A[1][1]-A[0][1]*A[1][0])*invdet;
}