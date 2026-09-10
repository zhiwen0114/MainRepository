#include <iostream>
#include "windows.h"
#include <array>
using namespace std;

class Box
{
public:
    float a, b, c;


    virtual void box(){
        cout << "基类" << endl;
    }

};

class BBox : public Box
{
public:
    void box(){
        cout << "子类" << endl;
    }
};

int main()
{
    SetConsoleOutputCP(65001);
    BBox box1;
    Box* pbox = &box1;
    Box& rbox = box1;

    box1.box();
    pbox->box();
    rbox.box();

    return 0;
}
