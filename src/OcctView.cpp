#include "OcctView.h"
#include <Aspect_DisplayConnection.hxx>
#include <AIS_Shape.hxx>
BEGIN_MESSAGE_MAP(COcctView,CWnd)
 ON_WM_CREATE() ON_WM_SIZE() ON_WM_MOUSEWHEEL()
 ON_WM_LBUTTONDOWN() ON_WM_LBUTTONUP()
 ON_WM_MBUTTONDOWN() ON_WM_MBUTTONUP() ON_WM_MOUSEMOVE()
END_MESSAGE_MAP()
BOOL COcctView::Create(CWnd* parent,UINT id) {
 return CWnd::CreateEx(WS_EX_CLIENTEDGE,AfxRegisterWndClass(CS_HREDRAW|CS_VREDRAW,::LoadCursor(nullptr,IDC_ARROW),(HBRUSH)(COLOR_WINDOW+1),nullptr),
  _T("OCCT viewport"),WS_CHILD|WS_VISIBLE|WS_CLIPSIBLINGS|WS_CLIPCHILDREN,CRect(0,0,10,10),parent,id);
}
int COcctView::OnCreate(LPCREATESTRUCT cs) {
 if(CWnd::OnCreate(cs)==-1)return -1;
 try{InitializeViewer();}catch(...){AfxMessageBox(_T("OCCT 图形视口初始化失败。"));}
 return 0;
}
void COcctView::InitializeViewer() {
 m_display=new Aspect_DisplayConnection();m_driver=new OpenGl_GraphicDriver(m_display);
 m_viewer=new V3d_Viewer(m_driver);m_viewer->SetDefaultLights();m_viewer->SetLightOn();
 m_context=new AIS_InteractiveContext(m_viewer);m_view=m_viewer->CreateView();
 m_window=new WNT_Window((Aspect_Handle)GetSafeHwnd());m_view->SetWindow(m_window);
 if(!m_window->IsMapped())m_window->Map();
 m_view->SetBackgroundColor(Quantity_Color(0.93,0.95,0.98,Quantity_TOC_RGB));
 m_view->TriedronDisplay(Aspect_TOTP_LEFT_LOWER,Quantity_NOC_GRAY40,0.08,V3d_ZBUFFER);m_view->MustBeResized();
}
void COcctView::DisplayShapes(const std::vector<TopoDS_Shape>& shapes) {
 if(m_context.IsNull())return;m_context->RemoveAll(Standard_False);
 for(const auto& s:shapes)if(!s.IsNull()){Handle(AIS_Shape) a=new AIS_Shape(s);a->SetDisplayMode(AIS_Shaded);m_context->Display(a,Standard_False);}
 m_context->UpdateCurrentViewer();FitAll();
}
void COcctView::FitAll(){if(!m_view.IsNull()){m_view->FitAll(0.01,Standard_True);m_view->ZFitAll();}}
void COcctView::OnSize(UINT t,int x,int y){CWnd::OnSize(t,x,y);if(!m_view.IsNull()&&x>0&&y>0)m_view->MustBeResized();}
BOOL COcctView::OnMouseWheel(UINT f,short d,CPoint p){if(m_view.IsNull())return FALSE;ScreenToClient(&p);m_view->StartZoomAtPoint(p.x,p.y);m_view->ZoomAtPoint(p.x,p.y,p.x,p.y-d/4);return TRUE;}
void COcctView::OnLButtonDown(UINT,CPoint p){SetFocus();SetCapture();m_rotating=true;m_last=p;if(!m_view.IsNull())m_view->StartRotation(p.x,p.y);}
void COcctView::OnLButtonUp(UINT,CPoint){m_rotating=false;if(GetCapture()==this)ReleaseCapture();}
void COcctView::OnMButtonDown(UINT,CPoint p){SetFocus();SetCapture();m_panning=true;m_last=p;}
void COcctView::OnMButtonUp(UINT,CPoint){m_panning=false;if(GetCapture()==this)ReleaseCapture();}
void COcctView::OnMouseMove(UINT f,CPoint p){
 if(m_rotating&&(f&MK_LBUTTON)&&!m_view.IsNull())m_view->Rotation(p.x,p.y);
 else if(m_panning&&(f&MK_MBUTTON)&&!m_view.IsNull()){m_view->Pan(p.x-m_last.x,m_last.y-p.y);m_last=p;}
}
