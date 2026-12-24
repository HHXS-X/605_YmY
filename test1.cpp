#include <GL/freeglut.h>
#include <cstdio>

float r = 1.0f;
float g = 0.0f;
float b = 0.0f;

void display()
{
    glClearColor(0.2f, 0.3f, 0.4f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    glBegin(GL_TRIANGLES);

    glColor3f(r, g, b);
    glVertex2f(0.0f, 0.5f);

    glColor3f(r, g, b);
    glVertex2f(-0.5f, -0.5f);

    glColor3f(r, g, b);
    glVertex2f(0.5f, -0.5f);

    glEnd();

    glFlush();
}

void keyboard(unsigned char key, int x, int y)
{
    if (key == 'r' || key == 'R')
    {
        r = 1.0f;
        g = 0.0f;
        b = 0.0f;
        printf("switch to RED\n");
        glutPostRedisplay();
    }
    else if (key == 'g' || key == 'G')
    {
        r = 0.0f;
        g = 1.0f;
        b = 0.0f;
        printf("switch to GREEN\n");
        glutPostRedisplay();
    }
    else if (key == 'b' || key == 'B')
    {
        r = 0.0f;
        g = 0.0f;
        b = 1.0f;
        printf("switch to BLUE\n");
        glutPostRedisplay();
    }
    else if (key == 27)
    {
        printf("ESC pressed, exit\n");
        exit(0);
    }
}

void mouse(int button, int state, int x, int y)
{
    if (button == GLUT_LEFT_BUTTON && state == GLUT_DOWN)
    {
        printf("left click: x=%d, y=%d\n", x, y);
    }
}

void motion(int x, int y)
{
    printf("drag: x=%d, y=%d\n", x, y);
}

int main(int argc, char** argv)
{
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_SINGLE | GLUT_RGB);
    glutInitWindowSize(500, 500);
    glutCreateWindow("Interactive Test");

    glutDisplayFunc(display);
    glutKeyboardFunc(keyboard);
    glutMouseFunc(mouse);
    glutMotionFunc(motion);

    glutMainLoop();
    return 0;
}