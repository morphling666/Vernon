#include "curve.h"
#include <iostream>
using namespace std;

void Curve::MouseCallback(GLFWwindow *window, int button, int action, int mods,
						std::pair<double,double> &curPos,std::pair<double,double> &prevPos){
	if(action == GLFW_PRESS){
		switch(button){
			case GLFW_MOUSE_BUTTON_LEFT:
				ControlPoint.push_back(curPos.first);
				ControlPoint.push_back(curPos.second);
				ControlPoint.push_back(0.0f);
				cout<<"idx:"<<ControlPoint.size()/3<<" x, y "<<curPos.first<<", "<<curPos.second<<endl;
				break;
			case GLFW_MOUSE_BUTTON_RIGHT:
				for(int i=0;i<ControlPoint.size()/3;++i){
					if(abs(curPos.first-ControlPoint[3*i])<0.05f && abs(curPos.second-ControlPoint[3*i+1])<0.05f){
						cout<<"hit"<<endl;
						hit = true;
						hit_index = i;
					}
				}
				break;
			default:
				break;
		}
	}else if(action == GLFW_RELEASE){
		switch(button){
			case GLFW_MOUSE_BUTTON_RIGHT:
				cout<<"release"<<endl;
				if(hit){
					cout<<"change vertex"<<endl;
					ControlPoint[3*hit_index] = curPos.first;
					ControlPoint[3*hit_index+1] = curPos.second;
					hit = false;
				}
				break;
			default:
				break;
		}
	}
}
void Curve::draw(int idx, vector<GLfloat> &point, int mode){
    //顶点数组对象：Vertex Array Object，VAO
    //顶点缓冲对象：Vertex Buffer Object，VBO
	unsigned int VBO,VAO;
	glGenVertexArrays(1,&VAO);
	glGenBuffers(1,&VBO);
	glBindVertexArray(VAO);
	glBindBuffer(GL_ARRAY_BUFFER,VBO);
	glBufferData(GL_ARRAY_BUFFER,3*idx*sizeof(GLfloat),point.data(),GL_STATIC_DRAW);
	glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,3*sizeof(float),(void*)0);
	glEnableVertexAttribArray(0);
	glDrawArrays(mode,0,idx);//draw point
	glDeleteVertexArrays(1,&VAO);
	glDeleteBuffers(1,&VBO);
}

void Curve::draw(int mode){
    int n = ControlPoint.size()/3;
    int m = n/2+1;
    draw(n,ControlPoint,GL_POINTS);
    switch(mode){
        case PolynomialMode:
            Polynomial(n);
            break;
        case GaussMode:
            Gauss(n);
            break;
        case LeastSquaresMethodMode:
            LeastSquaresMethod(n, m);
            break;
        case RidgeRegressionMode:
            RidgeRegression(n, m);
            break;
        default:
            cerr<<"Unsupported Mode: "<<mode<<endl;
            break;
    }
    InterpolationPoint.clear();
}

float Curve::PolynomialCompute(GLfloat x, Eigen::VectorXf &a, int n){
	float y = 0.0f;
	for(int i=0;i<n;++i){
		y += a(i) * powf(x,i);
	}
	return y;
}

void Curve::Polynomial(int n){
	if(n >0){
		Eigen::VectorXf vec_y(n);
		for(int i=0;i<n;i++){
			vec_y(i) = ControlPoint[3*i+1];
		}
		Eigen::MatrixXf mat_x(n, n);
		for(int i=0;i<n;i++){
			for(int j=0;j<n;j++)
				mat_x(i,j) = powf(ControlPoint[3*i],j);
		}
		Eigen::VectorXf vec_a(n);
		vec_a = mat_x.inverse() * vec_y;
		float stride = 0.01f;
		float smallest = ControlPoint[0];
		float biggest = ControlPoint[0];
		for(int i=0;i<n;++i){
			biggest = (ControlPoint[3*i] > biggest)?ControlPoint[3*i]:biggest;
			smallest = (ControlPoint[3*i] < smallest)?ControlPoint[3*i]:smallest;
		}
		int gap = (int)((biggest-smallest)/stride);
		for(int j=0;j<gap+1;++j){
            InterpolationPoint.push_back(smallest + j*stride);
            InterpolationPoint.push_back(PolynomialCompute(InterpolationPoint[3*j],vec_a,n));
            InterpolationPoint.push_back(0.0f);
		}
		if(n > 1)
			draw(gap+1,InterpolationPoint,GL_LINE_STRIP);
	}
}

float Curve::GaussCompute(GLfloat x, Eigen::VectorXf &b, int n){
	float y = 0.0f;
	for(int i=0;i<n;++i){
		y += b(i) * expf(-powf(x-ControlPoint[3*i],2)/(2*1.0f));
	}
	return y;
}

void Curve::Gauss(int n){
	if(n > 0){
		Eigen::VectorXf vec_y(n);
		float b0 = 0.1f;
		for(int i=0;i<n;i++){
			vec_y(i) = ControlPoint[3*i+1] - b0;
		}
		Eigen::MatrixXf mat_x(n, n);
		for(int i=0;i<n;i++){
			for(int j=0;j<n;j++)
				mat_x(i,j) = expf(-powf(ControlPoint[3*i]-ControlPoint[3*j],2)/(2*1.0f));
		}
		Eigen::VectorXf vec_b(n);
		vec_b = mat_x.inverse() * vec_y;
		float stride = 0.01f;
		float smallest = ControlPoint[0];
		float biggest = ControlPoint[0];
		for(int i=0;i<n;++i){
			biggest = (ControlPoint[3*i] > biggest)?ControlPoint[3*i]:biggest;
			smallest = (ControlPoint[3*i] < smallest)?ControlPoint[3*i]:smallest;
		}
		int gap = (int)((biggest-smallest)/stride);
		for(int j=0;j<gap+1;++j){
            InterpolationPoint.push_back(smallest + j*stride);
            InterpolationPoint.push_back(b0 + GaussCompute(InterpolationPoint[3*j],vec_b,n));
            InterpolationPoint.push_back(0.0f);
		}
		if(n > 1)
			draw(gap+1,InterpolationPoint,GL_LINE_STRIP);
	}
}

float Curve::LeastSquaresCompute(GLfloat x, Eigen::VectorXf &b, int m){
	float y = 0.0f;
	for(int i=0;i<m;++i){
		y += b(i) * powf(x,i);
	}
	return y;	
}
void Curve::LeastSquaresMethod(int n, int m){
	if(n > 0){
		Eigen::VectorXf vec_y(n);
		for(int i=0;i<n;i++){
			vec_y(i) = ControlPoint[3*i+1];
		}
		Eigen::MatrixXf mat_x(n, m);
		for(int i=0;i<n;i++){
			for(int j=0;j<m;j++)
				mat_x(i,j) = powf(ControlPoint[3*i],j);
		}
		Eigen::VectorXf vec_b(n);
		Eigen::MatrixXf mat_xtx(m, m);
		mat_xtx = mat_x.transpose() * mat_x;
		vec_b = mat_xtx.inverse() * mat_x.transpose() * vec_y;
		float stride = 0.01f;
		float smallest = ControlPoint[0];
		float biggest = ControlPoint[0];
		for(int i=0;i<n;++i){
			biggest = (ControlPoint[3*i] > biggest)?ControlPoint[3*i]:biggest;
			smallest = (ControlPoint[3*i] < smallest)?ControlPoint[3*i]:smallest;
		}
		int gap = (int)((biggest-smallest)/stride);
		for(int j=0;j<gap+1;++j){
            InterpolationPoint.push_back(smallest + j*stride);
            InterpolationPoint.push_back(LeastSquaresCompute(InterpolationPoint[3*j],vec_b,m));
            InterpolationPoint.push_back(0.0f);
			// InterpolationPoint[3*j] = smallest + j*stride;
			// InterpolationPoint[3*j+1] = LeastSquaresCompute(InterpolationPoint[3*j],vec_b,m);
			// InterpolationPoint[3*j+2] = 0.0f;
		}
		if(n > 1)
			draw(gap+1,InterpolationPoint,GL_LINE_STRIP);
	}	
}
void Curve::RidgeRegression(int n, int m){
	float lambda = 0.1f;
	if(n > 0){
		Eigen::VectorXf vec_y(n);
		for(int i=0;i<n;i++){
			vec_y(i) = ControlPoint[3*i+1];
		}
		Eigen::MatrixXf mat_x(n, m);
		for(int i=0;i<n;i++){
			for(int j=0;j<m;j++)
				mat_x(i,j) = powf(ControlPoint[3*i],j);
		}
		Eigen::VectorXf vec_b(n);
		Eigen::MatrixXf mat_xtx(m, m);
		Eigen::MatrixXf Identity(m, m);
		for(int i=0;i<m;++i)
			for(int j=0;j<m;++j)
				Identity(i,j) = (i==j)?1.0f:0.0f;
		mat_xtx = mat_x.transpose() * mat_x + lambda * Identity;
		vec_b = mat_xtx.inverse()  * mat_x.transpose() * vec_y;
		float stride = 0.01f;
		float smallest = ControlPoint[0];
		float biggest = ControlPoint[0];
		for(int i=0;i<n;++i){
			biggest = (ControlPoint[3*i] > biggest)?ControlPoint[3*i]:biggest;
			smallest = (ControlPoint[3*i] < smallest)?ControlPoint[3*i]:smallest;
		}
		int gap = (int)((biggest-smallest)/stride);
		for(int j=0;j<gap+1;++j){
            InterpolationPoint.push_back(smallest + j*stride);
            InterpolationPoint.push_back(LeastSquaresCompute(InterpolationPoint[3*j],vec_b,m));
            InterpolationPoint.push_back(0.0f);
		}
		if(n > 1)
			draw(gap+1,InterpolationPoint,GL_LINE_STRIP);
	}	
}