#ifndef MPC_STRUCT_HPP
#define MPC_STRUCT_HPP

#include <osqp/osqp.h>

struct CSC
{
    std::vector<OSQPFloat> x; // 0이 아닌 모든 값을 열 순서대로 저장한거
    std::vector<OSQPInt> i;   // x랑 1ㄷ1로 매칭되는건데 몇번째 행에 있는지 나타냄
    std::vector<OSQPInt> p;   // 각  열이 x배열(그리고 i 배열)의 어디에서 시작하는지를 가리키는 포인터?
    OSQPInt n_rows = 0, n_cols = 0, n_zero = 0;
};

#endif