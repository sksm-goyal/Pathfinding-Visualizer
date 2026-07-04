#include<SFML/Graphics.hpp>
#include<SFML/Audio.hpp>
#include<SFML/Window.hpp>
#include<iostream>
#include<functional>
#include<math.h>    
#include<float.h>
#include<vector>
#include<set>
#include<string.h>
#include<string>
#include<sstream>

using namespace std;
using namespace sf;
#define num 60      //number of cells in a row

//--------Dijkstra--------
vector<pair<int,int> > pathD;        //Shortest pathD
bool sptSet[num][num];      //explored cells

void findmin(float dist[num][num],int& min_x,int& min_y){
    float mini=FLT_MAX;
    for(int i=0;i<num;i++)
        for(int j=0;j<num;j++)
            if(sptSet[i][j]==false && dist[i][j]<mini){
                mini=dist[i][j];
                min_x=i;
                min_y=j;
            }
}

void findpath(pair<int,int> previous[num][num],float dist[num][num],int dest_x,int dest_y,int source_x,int source_y){
    cout<<"\nLength of Dijkstra path is: "<<dist[dest_x][dest_y]<<endl;
    while(previous[dest_x][dest_y].first!=source_x || previous[dest_x][dest_y].second!=source_y){
        sf::sleep(milliseconds(10));        //delay shortest pathD
        pathD.push_back(make_pair(previous[dest_x][dest_y].first,previous[dest_x][dest_y].second));
        int save_x=dest_x,save_y=dest_y;
        dest_x=previous[save_x][save_y].first;
        dest_y=previous[save_x][save_y].second;
    }
}

void dijkstra(int source_x,int source_y,int dest_x,int dest_y,int grid[num][num]){
    pair<int,int> previous[num][num];
    float dist[num][num];
    for(int i=0;i<num;i++)
        for(int j=0;j<num;j++)
            dist[i][j]=FLT_MAX;
    dist[source_x][source_y]=0.0;
    int found=0;
    for(int i=0;i<num && found==0;i++) {
        for(int j=0;j<num && found==0;j++){
            int min_x=0,min_y=0;
            findmin(dist,min_x,min_y);
            sptSet[min_x][min_y]=true;
            if(sptSet[dest_x][dest_y]==true){
                found=1;
                break;
            }
            sf::sleep(milliseconds(1));        //delay exploration
            int possibleX[] = {0, 0, 1, -1, 1, -1, -1, 1};
            int possibleY[] = {1, -1, 0, 0, 1, 1, -1, -1};

            for(int k = 0; k < 8; ++k) {
                int newRow = min_x + possibleX[k];
                int newCol = min_y + possibleY[k];
                if(newRow >= 0 && newRow < num && newCol >= 0 && newCol < num) {
                    if(grid[newRow][newCol]==1 && sptSet[newRow][newCol]==false && dist[newRow][newCol]>dist[min_x][min_y]+1.0){
                        dist[newRow][newCol]=dist[min_x][min_y]+1.0;
                        previous[newRow][newCol]=make_pair(min_x,min_y);
                    }
                }
            }
        }
    }
    findpath(previous,dist,dest_x,dest_y,source_x,source_y);
}

//--------Astar--------
typedef pair<int,int> Pair;
typedef pair<float,pair<int,int>> Ppair;
bool closedList[num][num];
vector<Pair> pathA;

struct cell{
    int parent_x,parent_y;
    float f,g,h;
    cell() : f(FLT_MAX),g(FLT_MAX),h(FLT_MAX),parent_x(-1),parent_y(-1) {};
};

bool isDestination(int row,int col,Pair dest){
    return (row==dest.first && col==dest.second);
}

float calculateHvalue(int row,int col,Pair dest){
    int dx=abs(dest.first-row);
    int dy=abs(dest.second-col);
    return abs(dx-dy)+sqrt(2)*min(dx,dy);
}

void tracePath(Pair source,Pair dest,cell cellDetails[][num]){
    int i=cellDetails[dest.first][dest.second].parent_x,j=cellDetails[dest.first][dest.second].parent_y;
    while(!(i==source.first && j==source.second)){
        sf::sleep(milliseconds(10));
        pathA.push_back(make_pair(i,j));
        int temp_i=i;
        int temp_j=j;
        i=cellDetails[temp_i][temp_j].parent_x;
        j=cellDetails[temp_i][temp_j].parent_y;
    }
    cout<<"\nLength of A* path(g) is: "<<cellDetails[dest.first][dest.second].g<<endl;
}

void Astar(Pair source,Pair dest,int grid[][num]){
    set<Ppair> openList;
    cell cellDetails[num][num];
    int i= source.first,j=source.second;
    cellDetails[i][j].f=0.0;
    cellDetails[i][j].g=0.0;
    cellDetails[i][j].h=0.0;
    cellDetails[i][j].parent_x=i;
    cellDetails[i][j].parent_y=j;
    openList.insert(make_pair(0.0,make_pair(i,j)));
    bool destFound=false;
    int possibleX[] = {0, 0, 1, -1, 1, -1, -1, 1};
    int possibleY[] = {1, -1, 0, 0, 1, 1, -1, -1};
    
    while(!openList.empty()){
        Ppair p=*openList.begin();
        openList.erase(openList.begin());
        int r=p.second.first, c=p.second.second;
        closedList[r][c]=true;
        sf::sleep(milliseconds(1));
        
        if(isDestination(r,c,dest)==true){
            destFound=true;
            break;
        }
        for(int k = 0; k < 8; ++k) {
            int newRow = r + possibleX[k];
            int newCol = c + possibleY[k];
            if(newRow >= 0 && newRow < num && newCol >= 0 && newCol < num) {
                if(grid[newRow][newCol]==1 && closedList[newRow][newCol]==false){
                    cell successor;
                    successor.g=cellDetails[r][c].g+1.0;
                    successor.h=calculateHvalue(newRow,newCol,dest);
                    successor.f=successor.g+successor.h;
                    successor.parent_x=r;
                    successor.parent_y=c;
                    if(cellDetails[newRow][newCol].g>successor.g){
                        cellDetails[newRow][newCol]=successor;
                        openList.insert(make_pair(successor.f,make_pair(newRow,newCol)));
                    }
                }
            }
        }
    }
    if(destFound) tracePath(source,dest,cellDetails);
}

//--------main()--------
int main(){
    int filled[num][num];
    int grid[num][num];
    for(int i=0;i<num;i++) {
        for(int j=0;j<num;j++){
            if(i==0||i==59||j==0||j==59) grid[i][j]=0;
            else grid[i][j]=1;
            
            sptSet[i][j]=false;
            filled[i][j]=0;
        }
    }
    memset(closedList,false,sizeof(closedList));

    int source_x=2,source_y=2,dest_x=50,dest_y=56;
    Thread threadD(std::bind(&dijkstra,source_x,source_y,dest_x,dest_y,grid));
    Thread threadA(std::bind(&Astar,make_pair(source_x,source_y),make_pair(dest_x,dest_y),grid));
    
    RenderWindow window(VideoMode(800,600),"Pathfinder Visualizer");
    window.setFramerateLimit(60);

    sf::Font font;
    font.loadFromFile("assets/arial.ttf");
    
    // UI Panel Setup
    sf::Text text1("Run Dijkstra", font, 16);
    sf::Text text2("Run A*", font, 16);
    text1.setFillColor(Color(240, 240, 240));
    text2.setFillColor(Color(240, 240, 240));

    RectangleShape buttonStartD(Vector2f(140,40));
    buttonStartD.setFillColor(Color(255, 120, 0)); // Fiery Orange
    buttonStartD.setPosition(630, 40);
    text1.setPosition(645, 50);

    RectangleShape buttonStartA(Vector2f(140,40));
    buttonStartA.setFillColor(Color(200, 50, 50)); // Deep Red
    buttonStartA.setPosition(630, 100);
    text2.setPosition(670, 110);
   
    // AESTHETIC PALETTE: Shapes are 9x9 to leave a clean 1px natural grid gap
    Vector2f cellSize(9.f, 9.f);
    
    RectangleShape rectangle(cellSize);       // Empty Cell
    rectangle.setFillColor(Color(230, 235, 240));
    
    RectangleShape brectangle(cellSize);      // Wall
    brectangle.setFillColor(Color(45, 50, 55));
    
    RectangleShape grectangle(cellSize);      // Dijkstra Path
    grectangle.setFillColor(Color(255, 140, 0));
    
    RectangleShape mrectangle(cellSize);      // A* Path
    mrectangle.setFillColor(Color(220, 60, 40));
    
    RectangleShape sourceRect(cellSize);      // Source
    sourceRect.setFillColor(Color(0, 120, 215));
    
    RectangleShape destRect(cellSize);        // Destination
    destRect.setFillColor(Color(215, 40, 40));
    
    RectangleShape yrectangle(cellSize);      // Explored Node
    yrectangle.setFillColor(Color(180, 210, 230));

    while(window.isOpen()){
        Event event;
        while(window.pollEvent(event)){
            if(event.type==Event::Closed || (event.type==Event::KeyPressed && event.key.code==Keyboard::Space))
                window.close();
                
            if(event.type==Event::MouseButtonPressed && event.mouseButton.button==Mouse::Left){
                int X = event.mouseButton.x;
                int Y = event.mouseButton.y;
                
                // Button Click Hitboxes
                if(X > 630 && X < 770 && Y > 40 && Y < 80) threadD.launch();
                if(X > 630 && X < 770 && Y > 100 && Y < 140) threadA.launch();
            }
        }
        
        // Mouse drawing logic
        if (Mouse::isButtonPressed(Mouse::Left)) {
            Vector2i mousePos = Mouse::getPosition(window);
            int row = mousePos.y / 10;
            int col = mousePos.x / 10;
            if (row >= 0 && row < num && col >= 0 && col < num) {
                if (!(row == source_x && col == source_y) && !(row == dest_x && col == dest_y))
                    grid[row][col] = 0;
            }
        }
        if (Mouse::isButtonPressed(Mouse::Right)) {
            Vector2i mousePos = Mouse::getPosition(window);
            int row = mousePos.y / 10;
            int col = mousePos.x / 10;
            if (row >= 0 && row < num && col >= 0 && col < num) {
                if (!(row == source_x && col == source_y) && !(row == dest_x && col == dest_y))
                    grid[row][col] = 1;
            }
        }

        // Clean slate for the UI panel background
        window.clear(Color(250, 250, 252)); 
        
        // Draw UI Sidebar
        RectangleShape sidebar(Vector2f(200, 600));
        sidebar.setPosition(600, 0);
        sidebar.setFillColor(Color(30, 35, 40)); // Dark industrial sidebar
        window.draw(sidebar);
        
        window.draw(buttonStartD);
        window.draw(buttonStartA);
        window.draw(text1);
        window.draw(text2);
        
        // Update Path Arrays
        if(!pathA.empty()){
            for(size_t i=0; i<pathA.size(); i++){
                filled[pathA[i].first][pathA[i].second]=1;
            }
        }
        if(!pathD.empty()){
            for(size_t i=0; i<pathD.size(); i++){
                filled[pathD[i].first][pathD[i].second]=1;
            }
        }
        
        filled[source_x][source_y]=1;
        filled[dest_x][dest_y]=1;

        // Render Grid
        for(int i=0; i<num; i++) {
            for(int j=0; j<num; j++) {
                float drawX = j * 10.f;
                float drawY = i * 10.f;

                if(grid[i][j] == 0) {
                    brectangle.setPosition(drawX, drawY);
                    window.draw(brectangle);
                } 
                else if (i == source_x && j == source_y) {
                    sourceRect.setPosition(drawX, drawY);
                    window.draw(sourceRect);
                }
                else if (i == dest_x && j == dest_y) {
                    destRect.setPosition(drawX, drawY);
                    window.draw(destRect);
                }
                else {
                    // Check Path First (so it draws over explored nodes)
                    bool isPath = false;
                    for(auto& p : pathD) { if(p.first == i && p.second == j) { grectangle.setPosition(drawX, drawY); window.draw(grectangle); isPath = true; break; } }
                    if(!isPath) {
                        for(auto& p : pathA) { if(p.first == i && p.second == j) { mrectangle.setPosition(drawX, drawY); window.draw(mrectangle); isPath = true; break; } }
                    }
                    
                    // Check Explored
                    if(!isPath) {
                        if(sptSet[i][j] || closedList[i][j]) {
                            yrectangle.setPosition(drawX, drawY);
                            window.draw(yrectangle);
                        } else {
                            rectangle.setPosition(drawX, drawY);
                            window.draw(rectangle);
                        }
                    }
                }
            }
        }
        window.display();
    }
    return 0;
}