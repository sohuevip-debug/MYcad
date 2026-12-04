#pragma once
#include <afxwin.h>
#include <AIS_InteractiveContext.hxx>
#include <V3d_Viewer.hxx>
#include <V3d_View.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <WNT_Window.hxx>
#include <vector>
#include <TopoDS_Shape.hxx>
class COcctView : public CWnd {
public:
 BOOL Create(CWnd* parent, UINT id);
 void DisplayShapes(const std::vector<TopoDS_Shape>& shapes);
 void FitAll();
protected:
 afx_msg int OnCreate(LPCREATESTRUCT cs);
 afx_msg void OnSize(UINT type,int cx,int cy);
 afx_msg BOOL OnMouseWheel(UINT flags,short delta,CPoint point);
 afx_msg void OnLButtonDown(UINT flags,CPoint point);
 afx_msg void OnLButtonUp(UINT flags,CPoint point);
 afx_msg void OnMButtonDown(UINT flags,CPoint point);
 afx_msg void OnMButtonUp(UINT flags,CPoint point);
 afx_msg void OnMouseMove(UINT flags,CPoint point);
 DECLARE_MESSAGE_MAP()
private:
 void InitializeViewer();
 Handle(Aspect_DisplayConnection) m_display;
 Handle(OpenGl_GraphicDriver) m_driver;
 Handle(V3d_Viewer) m_viewer;
 Handle(V3d_View) m_view;
 Handle(AIS_InteractiveContext) m_context;
 Handle(WNT_Window) m_window;
 CPoint m_last;
 bool m_rotating=false,m_panning=false;
};
